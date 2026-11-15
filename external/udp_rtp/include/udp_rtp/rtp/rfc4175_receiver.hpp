#ifndef UDP_RTP_RTP_RFC4175_RECEIVER_HPP
#define UDP_RTP_RTP_RFC4175_RECEIVER_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/video/frame.hpp"
#include "udp_rtp/video/video_stream_format.hpp"

namespace udp_rtp::rtp {

enum class incomplete_frame_policy {
    discard,
    deliver_with_missing_regions
};

struct rfc4175_receiver_config {
    std::uint8_t payload_type{96};
    // When unset, the receiver learns and then locks to the first valid SSRC.
    std::optional<std::uint32_t> expected_ssrc;
    video::video_stream_format format;
    // Zero selects the minimum tightly packed YUYV stride.
    std::size_t output_stride_bytes{0};
    std::size_t reorder_window_packets{256};
    std::size_t max_in_progress_frames{2};
    // RTP packets are UDP payloads, whose IPv4 protocol maximum is 65,507.
    std::size_t max_packet_bytes{65'507};
    std::chrono::milliseconds incomplete_frame_timeout{100};
    incomplete_frame_policy incomplete_policy{incomplete_frame_policy::discard};
};

struct missing_frame_region {
    std::uint16_t row{0};
    std::uint16_t pixel_offset{0};
    std::uint16_t pixel_count{0};
};

struct received_video_frame {
    video::const_frame_view frame;
    std::uint32_t timestamp{0};
    std::uint32_t ssrc{0};
    bool complete{false};
    // Borrowed for the duration of frame_sink::deliver only.
    std::span<const missing_frame_region> missing_regions;
};

class frame_sink {
public:
    virtual ~frame_sink() = default;
    // Frame and missing-region spans are borrowed only for this call. Success
    // means the sink consumed or copied them before deliver returns.
    [[nodiscard]] virtual result<void> deliver(
        const received_video_frame& frame) noexcept = 0;
};

enum class packet_disposition {
    accepted,
    duplicate,
    stale
};

struct rfc4175_receiver_stats {
    std::uint64_t packets_received{0};
    std::uint64_t packets_accepted{0};
    std::uint64_t malformed_packets{0};
    std::uint64_t unexpected_payload_type_packets{0};
    std::uint64_t unexpected_ssrc_packets{0};
    std::uint64_t duplicate_packets{0};
    std::uint64_t reordered_packets{0};
    std::uint64_t lost_packets{0};
    std::uint64_t stale_packets{0};
    std::uint64_t fragments_received{0};
    std::uint64_t duplicate_fragments{0};
    std::uint64_t frames_complete{0};
    std::uint64_t frames_incomplete{0};
    std::uint64_t frames_dropped{0};
    std::uint64_t frames_expired{0};
    std::uint64_t frames_evicted{0};
};

class rfc4175_receiver {
public:
    using clock = std::chrono::steady_clock;

    rfc4175_receiver();
    ~rfc4175_receiver();

    rfc4175_receiver(rfc4175_receiver&& other) noexcept;
    rfc4175_receiver& operator=(rfc4175_receiver&& other) noexcept;

    rfc4175_receiver(const rfc4175_receiver&) = delete;
    rfc4175_receiver& operator=(const rfc4175_receiver&) = delete;

    [[nodiscard]] result<void> configure(
        const rfc4175_receiver_config& config) noexcept;
    // Applies a new format only between receive_packet/expire_frames calls.
    // Format changes are out of band: caller and peer must first coordinate
    // the updated SDP/configuration because media packets do not signal it.
    // This discards incomplete frames, preserves payload-type/SSRC and
    // sequence tracking, and clears timestamp retirement state so the peer
    // may restart its RTP timestamp with the new configuration.
    [[nodiscard]] result<void> reconfigure_stream(
        const video::video_stream_format& format) noexcept;
    [[nodiscard]] result<packet_disposition> receive_packet(
        std::span<const std::byte> packet,
        clock::time_point arrival_time,
        frame_sink& sink) noexcept;
    [[nodiscard]] result<void> expire_frames(
        clock::time_point current_time,
        frame_sink& sink) noexcept;
    [[nodiscard]] rfc4175_receiver_stats statistics() const noexcept;

private:
    class implementation;
    std::unique_ptr<implementation> implementation_;
};

} // namespace udp_rtp::rtp

#endif
