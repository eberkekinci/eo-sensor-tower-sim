#ifndef UDP_RTP_RTP_RFC4175_HPP
#define UDP_RTP_RTP_RFC4175_HPP

#include <cstddef>
#include <cstdint>
#include <span>

#include "udp_rtp/common/result.hpp"

namespace udp_rtp::rtp {

inline constexpr std::size_t rfc4175_extended_sequence_bytes = 2;
inline constexpr std::size_t rfc4175_scan_line_header_bytes = 6;
inline constexpr std::size_t rfc4175_ycbcr_422_8_pgroup_bytes = 4;
inline constexpr std::size_t rfc4175_ycbcr_422_8_pgroup_pixels = 2;
inline constexpr std::uint16_t rfc4175_max_coordinate = 32'767;

struct rfc4175_scan_line_header {
    std::uint16_t length_bytes{0};
    std::uint16_t line_number{0};
    bool field_identification{false};
    std::uint16_t pixel_offset{0};
    bool continuation{false};
};

struct parsed_rfc4175_payload_header {
    std::uint16_t extended_sequence_high{0};
    std::size_t scan_line_header_count{0};
    std::size_t payload_header_bytes{0};
    std::size_t video_data_bytes{0};
};

[[nodiscard]] constexpr std::uint32_t compose_extended_sequence_number(
    const std::uint16_t high,
    const std::uint16_t low) noexcept {
    return (static_cast<std::uint32_t>(high) << 16U) |
        static_cast<std::uint32_t>(low);
}

[[nodiscard]] constexpr std::uint16_t extended_sequence_high(
    const std::uint32_t sequence_number) noexcept {
    return static_cast<std::uint16_t>(sequence_number >> 16U);
}

[[nodiscard]] constexpr std::uint16_t extended_sequence_low(
    const std::uint32_t sequence_number) noexcept {
    return static_cast<std::uint16_t>(sequence_number);
}

[[nodiscard]] constexpr std::uint32_t next_extended_sequence_number(
    const std::uint32_t sequence_number) noexcept {
    return sequence_number + 1U;
}

[[nodiscard]] result<std::size_t> serialize_rfc4175_extended_sequence(
    std::uint16_t high,
    std::span<std::byte> output) noexcept;

[[nodiscard]] result<std::uint16_t> parse_rfc4175_extended_sequence(
    std::span<const std::byte> input) noexcept;

[[nodiscard]] result<std::size_t> serialize_rfc4175_scan_line_header(
    const rfc4175_scan_line_header& header,
    std::span<std::byte> output) noexcept;

[[nodiscard]] result<rfc4175_scan_line_header>
parse_rfc4175_scan_line_header(std::span<const std::byte> input) noexcept;

[[nodiscard]] result<void>
validate_progressive_ycbcr_422_8_scan_line_header(
    const rfc4175_scan_line_header& header) noexcept;

[[nodiscard]] result<std::size_t> serialize_rfc4175_payload_headers(
    std::uint16_t extended_sequence_high_value,
    std::span<const rfc4175_scan_line_header> scan_line_headers,
    std::span<std::byte> output) noexcept;

[[nodiscard]] result<parsed_rfc4175_payload_header>
parse_rfc4175_payload_header(
    std::span<const std::byte> payload,
    std::span<rfc4175_scan_line_header> scan_line_headers) noexcept;

[[nodiscard]] result<std::size_t> convert_yuyv_422_8_to_rfc4175(
    std::span<const std::byte> yuyv,
    std::span<std::byte> wire) noexcept;

[[nodiscard]] result<std::size_t> convert_rfc4175_422_8_to_yuyv(
    std::span<const std::byte> wire,
    std::span<std::byte> yuyv) noexcept;

} // namespace udp_rtp::rtp

#endif
