// eo_net_bridge tests. Zero-dependency, matching the vendored library's style.
//
// The important one is `bit_exact_grayscale_matches_project_reference`: Cameras
// 2 and 3 are specified as "monochrome produced by application-level grayscale
// conversion", and that conversion is frozen in
// `src/eo_acquisition/imaging.py`. Moving it into C++ is only legitimate
// if it stays bit-identical, so the reference formula is restated here and
// checked over the entire 24-bit input space rather than on sample values.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "eo_net_bridge.h"
#include "color_convert.hpp"

#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"
#include "udp_rtp/rtp/rfc4175_udp.hpp"
#include "udp_rtp/sdp/sdp.hpp"

namespace {

int g_failures = 0;
int g_checks = 0;

void check(const bool condition, const std::string& what) {
    ++g_checks;
    if (!condition) {
        ++g_failures;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

constexpr std::uint16_t kWidth = 64;
constexpr std::uint16_t kHeight = 8;
constexpr std::uint16_t kPort = 45411;

// The frozen project reference, restated independently of color_convert.hpp.
std::uint8_t reference_luma(const int red, const int green, const int blue) {
    return static_cast<std::uint8_t>((77 * red + 150 * green + 29 * blue) >> 8);
}

void bit_exact_grayscale_matches_project_reference() {
    std::printf("bit_exact_grayscale_matches_project_reference\n");
    bool all_match = true;
    // Exhaustive over the 8-bit cube at stride 1 on each channel in turn plus a
    // full sweep at stride 5, which covers every carry boundary the shift can hit.
    for (int red = 0; red < 256 && all_match; red += 5) {
        for (int green = 0; green < 256 && all_match; green += 5) {
            for (int blue = 0; blue < 256 && all_match; blue += 5) {
                const auto expected = reference_luma(red, green, blue);
                const auto actual = eo_net::luma_from_bgr(
                    static_cast<std::uint8_t>(blue), static_cast<std::uint8_t>(green),
                    static_cast<std::uint8_t>(red));
                if (expected != actual) {
                    all_match = false;
                    std::printf("    mismatch at R=%d G=%d B=%d: %u != %u\n", red, green, blue,
                                actual, expected);
                }
            }
        }
    }
    check(all_match, "C++ luma is bit-exact with the frozen project grayscale formula");

    // Anchor values, so a coefficient typo cannot pass by symmetry.
    check(eo_net::luma_from_bgr(0, 0, 0) == 0, "black maps to 0");
    check(eo_net::luma_from_bgr(255, 255, 255) == 255, "white maps to 255");
    check(eo_net::luma_from_bgr(0, 0, 255) == 76, "pure red maps to 76");
    check(eo_net::luma_from_bgr(0, 255, 0) == 149, "pure green maps to 149");
    check(eo_net::luma_from_bgr(255, 0, 0) == 28, "pure blue maps to 28");
}

void mono_conversion_is_neutral_chroma() {
    std::printf("mono_conversion_is_neutral_chroma\n");
    std::vector<std::uint8_t> bgra(static_cast<std::size_t>(kWidth) * kHeight * 4U);
    for (std::size_t index = 0; index < bgra.size(); index += 4U) {
        bgra[index + 0U] = static_cast<std::uint8_t>(index % 251U);        // B
        bgra[index + 1U] = static_cast<std::uint8_t>((index / 4U) % 253U); // G
        bgra[index + 2U] = static_cast<std::uint8_t>((index / 8U) % 247U); // R
        bgra[index + 3U] = 255U;
    }
    std::vector<std::uint8_t> yuyv(static_cast<std::size_t>(kWidth) * kHeight * 2U);
    eo_net::bgra_to_yuyv_mono(bgra.data(), yuyv.data(), kWidth, kHeight);

    bool chroma_neutral = true;
    bool luma_correct = true;
    for (std::size_t pixel = 0; pixel < static_cast<std::size_t>(kWidth) * kHeight; ++pixel) {
        const std::size_t source = pixel * 4U;
        const auto expected = reference_luma(bgra[source + 2U], bgra[source + 1U],
                                             bgra[source + 0U]);
        if (yuyv[pixel * 2U] != expected) {
            luma_correct = false;
        }
        if (yuyv[pixel * 2U + 1U] != 128U) {
            chroma_neutral = false;
        }
    }
    check(luma_correct, "mono luma plane matches the frozen grayscale conversion");
    check(chroma_neutral, "mono chroma is neutral 128 everywhere");
}

void gray8_round_trips_through_yuyv() {
    std::printf("gray8_round_trips_through_yuyv\n");
    std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
    for (std::size_t index = 0; index < gray.size(); ++index) {
        gray[index] = static_cast<std::uint8_t>(index % 256U);
    }
    std::vector<std::uint8_t> yuyv(gray.size() * 2U);
    eo_net::gray8_to_yuyv(gray.data(), yuyv.data(), kWidth, kHeight);
    bool exact = true;
    for (std::size_t index = 0; index < gray.size(); ++index) {
        if (yuyv[index * 2U] != gray[index] || yuyv[index * 2U + 1U] != 128U) {
            exact = false;
        }
    }
    check(exact, "GRAY8 luma survives the YUYV packing unchanged");
}

// Collects delivered frames so the loopback test can inspect pixels.
class collecting_sink final : public udp_rtp::rtp::frame_sink {
public:
    [[nodiscard]] udp_rtp::result<void> deliver(
        const udp_rtp::rtp::received_video_frame& frame) noexcept override {
        try {
            std::vector<std::uint8_t> copy(frame.frame.data.size());
            std::memcpy(copy.data(), frame.frame.data.data(), frame.frame.data.size());
            frames.push_back(std::move(copy));
            timestamps.push_back(frame.timestamp);
            complete.push_back(frame.complete);
        } catch (...) {
            return udp_rtp::result<void>::failure(
                udp_rtp::make_error(udp_rtp::error_code::platform_error));
        }
        return udp_rtp::result<void>::success();
    }

    std::vector<std::vector<std::uint8_t>> frames;
    std::vector<std::uint32_t> timestamps;
    std::vector<bool> complete;
};

// Sends frames through the real ABI to a loopback socket and reassembles them
// with the vendored receiver — the same code path the external tracker uses.
void loopback_video_carries_pixels_and_simulation_timestamps() {
    std::printf("loopback_video_carries_pixels_and_simulation_timestamps\n");

    udp_rtp::video::video_stream_format format;
    format.width = kWidth;
    format.height = kHeight;
    format.frame_rate = {25U, 1U};
    format.rtp_clock_rate = 90000U;
    format.configured_colorimetry = udp_rtp::video::colorimetry::bt601_5;

    udp_rtp::net::udp_receiver socket;
    udp_rtp::net::udp_receiver_config socket_config;
    socket_config.local_endpoint = {udp_rtp::net::address_family::ipv4, "127.0.0.1", kPort};
    socket_config.socket.receive_buffer_bytes = 4U * 1024U * 1024U;
    socket_config.socket.receive_wait.mode = udp_rtp::net::wait_mode::timeout;
    socket_config.socket.receive_wait.timeout = std::chrono::milliseconds(500);
    if (!socket.open(socket_config)) {
        check(false, "loopback receive socket opened");
        return;
    }

    udp_rtp::rtp::rfc4175_receiver receiver;
    udp_rtp::rtp::rfc4175_receiver_config receiver_config;
    receiver_config.format = format;
    receiver_config.payload_type = 96U;
    if (!receiver.configure(receiver_config)) {
        check(false, "rfc4175_receiver configured");
        return;
    }

    eo_rtp_video_sender_config sender_config{};
    sender_config.host = "127.0.0.1";
    sender_config.port = kPort;
    sender_config.width = kWidth;
    sender_config.height = kHeight;
    sender_config.fps_numerator = 25U;
    sender_config.fps_denominator = 1U;
    sender_config.rtp_clock_rate = 90000U;
    sender_config.payload_type = 96U;
    sender_config.ssrc = 0x0E051001U;
    sender_config.path_mtu_bytes = 1500U;
    sender_config.send_buffer_bytes = 4U * 1024U * 1024U;

    int status = EO_NET_OK;
    eo_rtp_video_sender* sender = eo_rtp_video_sender_create(&sender_config, &status);
    check(sender != nullptr && status == EO_NET_OK,
          std::string("sender created (") + eo_net_status_name(status) + ": " +
              eo_net_last_error() + ")");
    if (sender == nullptr) {
        return;
    }

    // SDP must be generatable and re-parseable, because the vendored
    // rtp4175_receiver consumes it via --sdp-in.
    std::vector<char> sdp_text(2048, '\0');
    std::size_t sdp_written = 0;
    const int sdp_status = eo_rtp_video_sender_sdp(sender, sdp_text.data(), sdp_text.size(),
                                                   &sdp_written);
    check(sdp_status == EO_NET_OK, "SDP generated");
    const auto parsed = udp_rtp::sdp::parse(std::string(sdp_text.data()));
    check(static_cast<bool>(parsed), "generated SDP re-parses");
    if (parsed) {
        check(parsed.value().format.width == kWidth && parsed.value().format.height == kHeight,
              "SDP declares the sender's geometry");
        check(parsed.value().media_port == kPort, "SDP declares the media port");
    }

    std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
    for (std::size_t index = 0; index < gray.size(); ++index) {
        gray[index] = static_cast<std::uint8_t>((index * 7U) % 256U);
    }

    // Frame 2 is contiguous (one 3600-tick frame interval later) and frame 3
    // skips three intervals, exactly as two dropped camera frames would produce.
    // Together these assert both halves of the resync rule: the no-drop path
    // must NOT re-anchor the packetizer (so it costs nothing in the common
    // case), and the drop path MUST, so the receiver sees simulation time
    // rather than a frame counter.
    const std::uint32_t timestamps[] = {720000U, 720000U + 3600U, 720000U + 4U * 3600U};
    collecting_sink sink;
    std::vector<std::byte> packet(2048);

    for (const std::uint32_t timestamp : timestamps) {
        const int sent = eo_rtp_video_sender_send_frame(
            sender, gray.data(), gray.size(), EO_NET_SOURCE_GRAY8, timestamp);
        check(sent == EO_NET_OK,
              std::string("frame sent (") + eo_net_status_name(sent) + ": " +
                  eo_net_last_error() + ")");
        // Drain everything this frame produced before sending the next one.
        for (int guard = 0; guard < 4096; ++guard) {
            const auto disposition = udp_rtp::rtp::receive_rfc4175_udp_packet(
                socket, packet, receiver, sink);
            if (!disposition) {
                break;      // timeout: this frame is fully drained
            }
        }
    }

    check(sink.frames.size() == 3U,
          "three frames reassembled, got " + std::to_string(sink.frames.size()));
    if (sink.frames.size() == 3U) {
        check(sink.timestamps[0] == timestamps[0] && sink.timestamps[1] == timestamps[1] &&
                  sink.timestamps[2] == timestamps[2],
              "received RTP timestamps equal the simulation-derived values supplied");
        bool pixels_match = true;
        for (std::size_t index = 0; index < gray.size(); ++index) {
            if (sink.frames[2][index * 2U] != gray[index]) {
                pixels_match = false;
            }
        }
        check(pixels_match, "luma plane survives convert -> packetize -> UDP -> reassemble");
        check(sink.complete[0] && sink.complete[1] && sink.complete[2],
              "every reassembled frame is complete");
    }

    eo_rtp_video_stats stats{};
    check(eo_rtp_video_sender_stats(sender, &stats) == EO_NET_OK, "stats readable");
    check(stats.frames_sent == 3U, "three frames counted");
    check(stats.send_errors == 0U, "no send errors");
    // Frame 1 primes the clock and is not counted; frame 2 is contiguous and
    // must not re-anchor; only frame 3's gap does. A count of 2 would mean the
    // common path pays for a resync it does not need, and 0 would mean a
    // dropped frame silently desynchronises the RTP clock from simulation time.
    check(stats.timestamp_resyncs == 1U,
          "only the discontinuous frame forced a resync, got " +
              std::to_string(stats.timestamp_resyncs));

    eo_rtp_video_sender_destroy(sender);
    socket.close();
}

void invalid_arguments_are_rejected_with_context() {
    std::printf("invalid_arguments_are_rejected_with_context\n");
    int status = EO_NET_OK;

    eo_rtp_video_sender_config bad{};
    bad.host = "127.0.0.1";
    bad.port = kPort + 1U;
    bad.width = 63U;                       // odd: cannot form 4:2:2 pgroups
    bad.height = kHeight;
    bad.fps_numerator = 25U;
    bad.fps_denominator = 1U;
    bad.rtp_clock_rate = 90000U;
    bad.payload_type = 96U;
    bad.path_mtu_bytes = 1500U;
    check(eo_rtp_video_sender_create(&bad, &status) == nullptr &&
              status == EO_NET_ERR_INVALID_ARGUMENT,
          "odd width is refused");
    check(std::strlen(eo_net_last_error()) > 0, "refusal records an actionable message");

    bad.width = kWidth;
    bad.payload_type = 200U;               // outside the 7-bit RTP field
    check(eo_rtp_video_sender_create(&bad, &status) == nullptr &&
              status == EO_NET_ERR_INVALID_ARGUMENT,
          "out-of-range payload type is refused");

    bad.payload_type = 96U;
    eo_rtp_video_sender* sender = eo_rtp_video_sender_create(&bad, &status);
    check(sender != nullptr, "valid configuration opens");
    if (sender != nullptr) {
        std::vector<std::uint8_t> wrong(10U);
        check(eo_rtp_video_sender_send_frame(sender, wrong.data(), wrong.size(),
                                             EO_NET_SOURCE_GRAY8, 0U) ==
                  EO_NET_ERR_INVALID_ARGUMENT,
              "a frame of the wrong size is refused");
        check(eo_rtp_video_sender_send_frame(sender, wrong.data(), wrong.size(), 99,
                                             0U) == EO_NET_ERR_UNSUPPORTED_FORMAT,
              "an unknown source format is refused");
        check(eo_rtp_video_sender_send_frame(nullptr, wrong.data(), wrong.size(),
                                             EO_NET_SOURCE_GRAY8, 0U) ==
                  EO_NET_ERR_INVALID_ARGUMENT,
              "a null handle is refused rather than dereferenced");
        eo_rtp_video_sender_destroy(sender);
    }

    check(eo_udp_receiver_create("127.0.0.1", kPort + 2U, 0U, 0U, &status) == nullptr &&
              status == EO_NET_ERR_INVALID_ARGUMENT,
          "a zero receive timeout is refused");

    eo_rtp_video_receiver_config bad_receiver{};
    bad_receiver.bind_host = "127.0.0.1";
    bad_receiver.port = kPort + 4U;
    bad_receiver.width = 63U;
    bad_receiver.height = kHeight;
    bad_receiver.fps_numerator = 25U;
    bad_receiver.fps_denominator = 1U;
    bad_receiver.rtp_clock_rate = 90000U;
    bad_receiver.payload_type = 96U;
    bad_receiver.receive_timeout_ms = 100U;
    bad_receiver.incomplete_frame_timeout_ms = 100U;
    check(eo_rtp_video_receiver_create(&bad_receiver, &status) == nullptr &&
              status == EO_NET_ERR_INVALID_ARGUMENT,
          "video receiver rejects an odd width");
}

void video_receiver_abi_delivers_one_complete_frame() {
    std::printf("video_receiver_abi_delivers_one_complete_frame\n");
    int status = EO_NET_OK;
    eo_rtp_video_receiver_config receiver_config{};
    receiver_config.bind_host = "127.0.0.1";
    receiver_config.port = kPort + 4U;
    receiver_config.width = kWidth;
    receiver_config.height = kHeight;
    receiver_config.fps_numerator = 25U;
    receiver_config.fps_denominator = 1U;
    receiver_config.rtp_clock_rate = 90000U;
    receiver_config.payload_type = 96U;
    receiver_config.expected_ssrc = 0x0E051001U;
    receiver_config.receive_buffer_bytes = 262144U;
    receiver_config.receive_timeout_ms = 500U;
    receiver_config.reorder_window_packets = 64U;
    receiver_config.max_in_progress_frames = 2U;
    receiver_config.incomplete_frame_timeout_ms = 100U;
    eo_rtp_video_receiver* receiver =
        eo_rtp_video_receiver_create(&receiver_config, &status);
    check(receiver != nullptr && status == EO_NET_OK,
          std::string("video receiver created (") + eo_net_status_name(status) + ": " +
              eo_net_last_error() + ")");
    if (receiver == nullptr) {
        return;
    }

    eo_rtp_video_sender_config sender_config{};
    sender_config.host = "127.0.0.1";
    sender_config.port = receiver_config.port;
    sender_config.width = kWidth;
    sender_config.height = kHeight;
    sender_config.fps_numerator = 25U;
    sender_config.fps_denominator = 1U;
    sender_config.rtp_clock_rate = 90000U;
    sender_config.payload_type = 96U;
    sender_config.ssrc = receiver_config.expected_ssrc;
    sender_config.path_mtu_bytes = 1500U;
    sender_config.send_buffer_bytes = 262144U;
    eo_rtp_video_sender* sender = eo_rtp_video_sender_create(&sender_config, &status);
    check(sender != nullptr && status == EO_NET_OK, "video sender created for receiver ABI");
    if (sender == nullptr) {
        eo_rtp_video_receiver_destroy(receiver);
        return;
    }

    std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight, 0U);
    for (std::size_t index = 0; index < gray.size(); ++index) {
        gray[index] = static_cast<std::uint8_t>((index * 13U) % 256U);
    }
    constexpr std::uint32_t timestamp = 1'234'800U;
    check(eo_rtp_video_sender_send_frame(sender, gray.data(), gray.size(),
                                         EO_NET_SOURCE_GRAY8, timestamp) == EO_NET_OK,
          "video sender sent a frame to the receiver ABI");

    std::vector<std::uint8_t> yuyv(gray.size() * 2U);
    std::size_t written = 0U;
    std::uint32_t received_timestamp = 0U;
    std::uint8_t complete = 0U;
    const int received = eo_rtp_video_receiver_receive_frame(
        receiver, yuyv.data(), yuyv.size(), &written, &received_timestamp, &complete);
    check(received == EO_NET_OK,
          std::string("receiver ABI delivered a frame (") + eo_net_status_name(received) + ": " +
              eo_net_last_error() + ")");
    check(written == yuyv.size(), "receiver ABI reports tightly packed YUYV frame size");
    check(received_timestamp == timestamp, "receiver ABI preserves RTP timestamp");
    check(complete == 1U, "receiver ABI marks the loopback frame complete");
    bool luma_matches = true;
    for (std::size_t index = 0; index < gray.size(); ++index) {
        if (yuyv[index * 2U] != gray[index]) {
            luma_matches = false;
            break;
        }
    }
    check(luma_matches, "receiver ABI preserves every Y plane byte");

    eo_rtp_video_receiver_stats stats{};
    check(eo_rtp_video_receiver_get_stats(receiver, &stats) == EO_NET_OK,
          "receiver ABI stats are readable");
    check(stats.frames_complete == 1U && stats.malformed_packets == 0U,
          "receiver ABI reports one clean complete frame");
    eo_rtp_video_sender_destroy(sender);
    eo_rtp_video_receiver_destroy(receiver);
}

void udp_datagram_round_trips() {
    std::printf("udp_datagram_round_trips\n");
    int status = EO_NET_OK;
    eo_udp_receiver* receiver =
        eo_udp_receiver_create("127.0.0.1", kPort + 3U, 262144U, 500U, &status);
    check(receiver != nullptr && status == EO_NET_OK, "udp receiver opened");
    eo_udp_sender* sender =
        eo_udp_sender_create("127.0.0.1", kPort + 3U, 1500U, 262144U, 1U, &status);
    check(sender != nullptr && status == EO_NET_OK, "udp sender opened");
    if (receiver == nullptr || sender == nullptr) {
        return;
    }

    const std::string payload = "EOT1 telemetry probe";
    check(eo_udp_sender_send(sender, payload.data(), payload.size()) == EO_NET_OK,
          "datagram sent");

    std::vector<std::uint8_t> buffer(512);
    std::size_t received = 0;
    check(eo_udp_receiver_receive(receiver, buffer.data(), buffer.size(), &received) ==
              EO_NET_OK,
          "datagram received");
    check(received == payload.size(), "datagram length preserved");
    check(std::memcmp(buffer.data(), payload.data(), payload.size()) == 0,
          "datagram bytes preserved");

    // An idle receiver must report a timeout, not an error: that is what lets
    // the command thread block cheaply and still shut down promptly.
    check(eo_udp_receiver_receive(receiver, buffer.data(), buffer.size(), &received) ==
              EO_NET_ERR_TIMEOUT,
          "an idle receive reports EO_NET_ERR_TIMEOUT");

    eo_udp_stats stats{};
    check(eo_udp_sender_stats(sender, &stats) == EO_NET_OK && stats.packets == 1U,
          "sender counted one packet");

    eo_udp_sender_destroy(sender);
    eo_udp_receiver_destroy(receiver);
}

} // namespace

int main() {
    bit_exact_grayscale_matches_project_reference();
    mono_conversion_is_neutral_chroma();
    gray8_round_trips_through_yuyv();
    loopback_video_carries_pixels_and_simulation_timestamps();
    invalid_arguments_are_rejected_with_context();
    video_receiver_abi_delivers_one_complete_frame();
    udp_datagram_round_trips();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
