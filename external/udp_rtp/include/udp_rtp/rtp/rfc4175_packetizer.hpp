#ifndef UDP_RTP_RTP_RFC4175_PACKETIZER_HPP
#define UDP_RTP_RTP_RFC4175_PACKETIZER_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/packet_size.hpp"
#include "udp_rtp/video/frame.hpp"

namespace udp_rtp::rtp {

struct rfc4175_packetizer_config {
    std::uint8_t payload_type{96};
    std::uint32_t ssrc{0};
    std::uint32_t initial_extended_sequence_number{0};
    std::uint32_t initial_timestamp{0};
    net::udp_packet_size_request packet_size;
};

class packet_sink {
public:
    virtual ~packet_sink() = default;
    // The packet span is borrowed only for this call and may be reused as soon
    // as emit returns. Success means the sink consumed or copied the packet.
    [[nodiscard]] virtual result<void> emit(
        std::span<const std::byte> packet) noexcept = 0;
};

class rfc4175_packetizer {
public:
    rfc4175_packetizer();
    ~rfc4175_packetizer();

    rfc4175_packetizer(rfc4175_packetizer&& other) noexcept;
    rfc4175_packetizer& operator=(rfc4175_packetizer&& other) noexcept;

    rfc4175_packetizer(const rfc4175_packetizer&) = delete;
    rfc4175_packetizer& operator=(const rfc4175_packetizer&) = delete;

    [[nodiscard]] result<void> configure(
        const rfc4175_packetizer_config& config,
        const video::video_stream_format& format) noexcept;
    // Preserves RTP sequence number and current timestamp, resets rational
    // timestamp fractional state for the new rate, and may be called only
    // after packetize has returned.
    [[nodiscard]] result<void> reconfigure_stream(
        const video::video_stream_format& format) noexcept;
    [[nodiscard]] result<void> packetize(
        const video::const_frame_view& frame,
        packet_sink& sink) noexcept;

private:
    class implementation;
    std::unique_ptr<implementation> implementation_;
};

} // namespace udp_rtp::rtp

#endif
