#ifndef UDP_RTP_RTP_RTP_HEADER_HPP
#define UDP_RTP_RTP_RTP_HEADER_HPP

#include <cstddef>
#include <cstdint>
#include <span>

#include "udp_rtp/common/result.hpp"

namespace udp_rtp::rtp {

inline constexpr std::size_t rtp_fixed_header_bytes = 12;
inline constexpr std::uint8_t rtp_version = 2;

// The initial profile emits only the 12-byte RTP v2 base header. Parsing
// explicitly rejects padding, header extensions, and CSRC lists with
// error_code::unsupported_feature rather than mislocating the payload.
struct rtp_header {
    bool marker{false};
    std::uint8_t payload_type{96};
    std::uint16_t sequence_number{0};
    std::uint32_t timestamp{0};
    std::uint32_t ssrc{0};
};

struct parsed_rtp_packet {
    rtp_header header;
    std::span<const std::byte> payload;
};

[[nodiscard]] constexpr std::uint16_t next_rtp_sequence_number(
    const std::uint16_t sequence_number) noexcept {
    return static_cast<std::uint16_t>(sequence_number + 1U);
}

[[nodiscard]] result<std::size_t> serialize_rtp_header(
    const rtp_header& header,
    std::span<std::byte> output) noexcept;

[[nodiscard]] result<parsed_rtp_packet> parse_rtp_packet(
    std::span<const std::byte> packet) noexcept;

} // namespace udp_rtp::rtp

#endif
