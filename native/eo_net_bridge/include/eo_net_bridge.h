/* eo_net_bridge — C ABI over the vendored udp_rtp library.
 *
 * This is the ONLY place the EO sensor tower project touches
 * `external/udp_rtp`. It exists for two reasons:
 *
 *  1. `ctypes.CDLL` releases the CPython GIL for the duration of every call
 *     made through it. `docs/reference/protocols.md` §4 makes that binding on
 *     this session: a consumer that holds the interpreter slows the simulation
 *     loop even across a correct, nonblocking queue boundary. Every entry point
 *     below is therefore coarse — one whole frame, one whole datagram — so the
 *     per-frame Python cost is one marshalled call rather than the ~469 that a
 *     per-packet ABI would require at 640x512 / MTU 1500.
 *
 *  2. It is the swap seam. Replacing `external/udp_rtp` with another UDP/RTP
 *     implementation means reimplementing this header and nothing else; no
 *     Python module in `controllers/eo_network` includes or names the vendored
 *     library. See `docs/network_integration.md` §"Replacing the transport".
 *
 * Threading contract. A handle is NOT internally synchronised. Each handle is
 * owned by exactly one thread — in this project, one pipeline consumer worker
 * per stream. Handles are independent of one another and may be used
 * concurrently from different threads.
 *
 * Error contract (`CLAUDE.md` §9: never suppress an error without context).
 * Every call returns `EO_NET_OK` or a negative `eo_net_status`. Nothing throws
 * across the ABI boundary; the implementation catches everything at the edge.
 */
#ifndef EO_NET_BRIDGE_H
#define EO_NET_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#  if defined(EO_NET_BRIDGE_BUILDING)
#    define EO_NET_API __declspec(dllexport)
#  else
#    define EO_NET_API __declspec(dllimport)
#  endif
#else
#  define EO_NET_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- status ---------------------------------------------------------- */
enum eo_net_status {
    EO_NET_OK = 0,
    EO_NET_ERR_INVALID_ARGUMENT = -1,
    EO_NET_ERR_OPEN_FAILED = -2,
    EO_NET_ERR_SEND_FAILED = -3,
    EO_NET_ERR_RECEIVE_FAILED = -4,
    EO_NET_ERR_PACKETIZE_FAILED = -5,
    EO_NET_ERR_UNSUPPORTED_FORMAT = -6,
    EO_NET_ERR_BUFFER_TOO_SMALL = -7,
    EO_NET_ERR_TIMEOUT = -8,
    EO_NET_ERR_WOULD_BLOCK = -9,
    EO_NET_ERR_TRUNCATED = -10,
    EO_NET_ERR_SDP_FAILED = -11,
    EO_NET_ERR_INTERNAL = -12
};

/* Source pixel layout handed to `eo_rtp_video_sender_send_frame`.
 *
 * The wire format is always YUYV 4:2:2 8-bit, because that is the only format
 * `external/udp_rtp` supports (`video/video_stream_format.hpp`). Conversion
 * happens here, inside one GIL-released call, rather than in Python.
 *
 * BGRA8_MONO reproduces the project's frozen application-level grayscale
 * conversion bit-exactly: Y = (77*R + 150*G + 29*B) >> 8, the ITU-R BT.601 Q8
 * weights in `src/eo_acquisition/imaging.py`. Chroma is set neutral
 * (128), so Cameras 2 and 3 remain genuinely monochrome on a wire format that
 * has no mono variant. `tests/eo_net_bridge_tests.cpp` asserts the bit-exact
 * match against that reference. */
enum eo_net_source_format {
    EO_NET_SOURCE_BGRA8_COLOR = 0, /* Camera 1: full colour BT.601 conversion */
    EO_NET_SOURCE_BGRA8_MONO = 1,  /* Cameras 2/3: frozen luma, neutral chroma */
    EO_NET_SOURCE_GRAY8 = 2,       /* pre-converted 8-bit luma, neutral chroma */
    EO_NET_SOURCE_YUYV422 = 3      /* already YUYV 4:2:2, passed through */
};

/* Human-readable name for a status code. Never NULL. */
EO_NET_API const char* eo_net_status_name(int status);

/* Detail for the most recent failure ON THE CALLING THREAD. Never NULL; empty
 * when no failure has been recorded. Valid until this thread's next call. */
EO_NET_API const char* eo_net_last_error(void);

/* ---- RFC 4175 video sender ------------------------------------------- */
typedef struct eo_rtp_video_sender eo_rtp_video_sender;

typedef struct {
    const char* host;             /* destination IPv4 literal */
    uint16_t port;
    uint16_t width;               /* must be even: a 4:2:2 pgroup is 2 pixels */
    uint16_t height;
    uint32_t fps_numerator;       /* 25/1 at the project baseline */
    uint32_t fps_denominator;
    uint32_t rtp_clock_rate;      /* 90000 */
    uint8_t payload_type;         /* dynamic, 96..127 */
    uint32_t ssrc;
    uint32_t path_mtu_bytes;      /* 1500 unless the path is jumbo-capable */
    uint32_t send_buffer_bytes;   /* SO_SNDBUF; 0 leaves the OS default */
    /* Nonzero calls connect() on the socket. Default OFF, and that default is
     * deliberate: a connected UDP socket receives ICMP port-unreachable and
     * fails the NEXT send with ECONNREFUSED whenever no receiver is listening.
     * A sensor stream must keep transmitting whether or not the tracker happens
     * to be running, so an unconnected sendto() is the correct behaviour for an
     * outbound stream. Enable it when the peer is known to be up and the ICMP
     * feedback is wanted as a diagnostic. */
    uint8_t connect_to_destination;
} eo_rtp_video_sender_config;

typedef struct {
    uint64_t frames_sent;
    uint64_t packets_sent;
    uint64_t bytes_sent;
    uint64_t send_errors;
    uint64_t timestamp_resyncs;   /* frames whose RTP clock was re-anchored */
} eo_rtp_video_stats;

EO_NET_API eo_rtp_video_sender* eo_rtp_video_sender_create(
    const eo_rtp_video_sender_config* config, int* status);

/* Convert, packetize and send one frame.
 *
 * `rtp_timestamp` is supplied by the caller for EVERY frame and is derived from
 * Webots simulation time, never from a frame counter and never from wall time
 * (`docs/reference/requirements.md` §8). The vendored
 * packetizer advances its own timestamp by one frame interval internally, which
 * silently diverges from simulation time as soon as the bounded camera queue
 * drops a frame. This function mirrors that advance and re-anchors the
 * packetizer whenever the two disagree, counting each re-anchor in
 * `timestamp_resyncs`. The common no-drop path costs nothing extra. */
EO_NET_API int eo_rtp_video_sender_send_frame(
    eo_rtp_video_sender* sender, const void* data, size_t bytes,
    int source_format, uint32_t rtp_timestamp);

/* RFC 4175 SDP for this sender, matching `--sdp-in` of the vendored
 * `rtp4175_receiver`. Writes a NUL-terminated string; `written` excludes it. */
EO_NET_API int eo_rtp_video_sender_sdp(
    eo_rtp_video_sender* sender, char* out, size_t capacity, size_t* written);

EO_NET_API int eo_rtp_video_sender_stats(
    eo_rtp_video_sender* sender, eo_rtp_video_stats* out);

EO_NET_API void eo_rtp_video_sender_destroy(eo_rtp_video_sender* sender);

/* ---- RFC 4175 video receiver ----------------------------------------- */
/*
 * The external consumer receives complete video frames outside Webots. This is the
 * receive-side equivalent of the frame-granular sender ABI above: Python calls
 * one blocking function per delivered frame, never once per RTP packet.  A
 * receiver handle is owned by one dedicated receiver thread.
 *
 * `expected_ssrc == 0` means learn and lock to the first valid SSRC.  The
 * project uses nonzero SSRCs, so zero is an unambiguous request for that
 * vendor-supported behaviour.
 */
typedef struct eo_rtp_video_receiver eo_rtp_video_receiver;

typedef struct {
    const char* bind_host;
    uint16_t port;
    uint16_t width;
    uint16_t height;
    uint32_t fps_numerator;
    uint32_t fps_denominator;
    uint32_t rtp_clock_rate;
    uint8_t payload_type;
    uint32_t expected_ssrc;
    uint32_t receive_buffer_bytes;
    uint32_t receive_timeout_ms;
    uint32_t reorder_window_packets;
    uint32_t max_in_progress_frames;
    uint32_t incomplete_frame_timeout_ms;
} eo_rtp_video_receiver_config;

typedef struct {
    uint64_t udp_packets;
    uint64_t udp_bytes;
    uint64_t udp_errors;
    uint64_t packets_accepted;
    uint64_t malformed_packets;
    uint64_t unexpected_payload_type_packets;
    uint64_t unexpected_ssrc_packets;
    uint64_t duplicate_packets;
    uint64_t reordered_packets;
    uint64_t lost_packets;
    uint64_t stale_packets;
    uint64_t frames_complete;
    uint64_t frames_incomplete;
    uint64_t frames_dropped;
    uint64_t frames_expired;
    uint64_t frames_evicted;
} eo_rtp_video_receiver_stats;

EO_NET_API eo_rtp_video_receiver* eo_rtp_video_receiver_create(
    const eo_rtp_video_receiver_config* config, int* status);

/*
 * Blocks until a complete/incomplete frame is delivered or the configured
 * receive timeout expires. `out` must hold the configured tightly packed YUYV
 * frame (width * height * 2 bytes). `complete` is 1 only when RTP reassembly
 * found no missing regions. The returned timestamp is the original 32-bit RTP
 * timestamp; unwrapping and metadata joins remain consumer responsibilities.
 */
EO_NET_API int eo_rtp_video_receiver_receive_frame(
    eo_rtp_video_receiver* receiver, void* out, size_t capacity,
    size_t* written, uint32_t* rtp_timestamp, uint8_t* complete);

EO_NET_API int eo_rtp_video_receiver_get_stats(
    eo_rtp_video_receiver* receiver, eo_rtp_video_receiver_stats* out);
EO_NET_API void eo_rtp_video_receiver_destroy(eo_rtp_video_receiver* receiver);

/* ---- plain UDP datagram sender (telemetry, metadata, gimbal state) ---- */
/* RFC 4175 carries video only, and `udp_test_protocol.hpp` states in its own
 * header that it is for the vendored diagnostic tools rather than a payload
 * format. Non-video streams therefore use ordinary datagrams carrying the
 * project schema documented in `docs/reference/protocols.md` §6. */
typedef struct eo_udp_sender eo_udp_sender;

typedef struct {
    uint64_t packets;
    uint64_t bytes;
    uint64_t errors;
} eo_udp_stats;

/* `connect_to_destination` carries the same meaning and the same default-off
 * rationale as the video sender's field above. */
EO_NET_API eo_udp_sender* eo_udp_sender_create(
    const char* host, uint16_t port, uint32_t path_mtu_bytes,
    uint32_t send_buffer_bytes, uint8_t connect_to_destination, int* status);

EO_NET_API int eo_udp_sender_send(
    eo_udp_sender* sender, const void* data, size_t bytes);

EO_NET_API int eo_udp_sender_stats(eo_udp_sender* sender, eo_udp_stats* out);
EO_NET_API void eo_udp_sender_destroy(eo_udp_sender* sender);

/* ---- UDP receiver (inbound command channel) -------------------------- */
/* `receive_timeout_ms` must be nonzero. The command receiver runs on its own
 * thread and blocks here with a timeout: the wait happens inside a GIL-released
 * ctypes call, so it costs the simulation loop nothing, and the timeout bounds
 * shutdown latency without a polling loop. */
typedef struct eo_udp_receiver eo_udp_receiver;

EO_NET_API eo_udp_receiver* eo_udp_receiver_create(
    const char* bind_host, uint16_t port, uint32_t receive_buffer_bytes,
    uint32_t receive_timeout_ms, int* status);

/* EO_NET_OK with *received set, or EO_NET_ERR_TIMEOUT when idle. */
EO_NET_API int eo_udp_receiver_receive(
    eo_udp_receiver* receiver, void* buffer, size_t capacity, size_t* received);

EO_NET_API int eo_udp_receiver_stats(eo_udp_receiver* receiver, eo_udp_stats* out);
EO_NET_API void eo_udp_receiver_destroy(eo_udp_receiver* receiver);

#ifdef __cplusplus
}
#endif

#endif /* EO_NET_BRIDGE_H */
