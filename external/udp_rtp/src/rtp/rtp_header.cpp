#include "udp_rtp/rtp/rtp_header.hpp"

namespace udp_rtp::rtp {
namespace {

void write_u16_be(
    const std::uint16_t value,
    const std::span<std::byte> output) noexcept {
    output[0] = std::byte{static_cast<unsigned char>(value >> 8U)};
    output[1] = std::byte{static_cast<unsigned char>(value)};
}

void write_u32_be(
    const std::uint32_t value,
    const std::span<std::byte> output) noexcept {
    output[0] = std::byte{static_cast<unsigned char>(value >> 24U)};
    output[1] = std::byte{static_cast<unsigned char>(value >> 16U)};
    output[2] = std::byte{static_cast<unsigned char>(value >> 8U)};
    output[3] = std::byte{static_cast<unsigned char>(value)};
}

[[nodiscard]] std::uint16_t read_u16_be(
    const std::span<const std::byte> input) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(input[0]))
            << 8U) |
        static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(input[1]));
}

[[nodiscard]] std::uint32_t read_u32_be(
    const std::span<const std::byte> input) noexcept {
    return (static_cast<std::uint32_t>(
                std::to_integer<std::uint8_t>(input[0]))
            << 24U) |
        (static_cast<std::uint32_t>(
             std::to_integer<std::uint8_t>(input[1]))
         << 16U) |
        (static_cast<std::uint32_t>(
             std::to_integer<std::uint8_t>(input[2]))
         << 8U) |
        static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(input[3]));
}

} // namespace

result<std::size_t> serialize_rtp_header(
    const rtp_header& header,
    const std::span<std::byte> output) noexcept {
    if (header.payload_type > 127U) {
        return result<std::size_t>::failure(
            make_error(error_code::invalid_argument));
    }
    if (output.size() < rtp_fixed_header_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::buffer_too_small, 0, output.size()));
    }

    output[0] = std::byte{0x80};
    output[1] = std::byte{static_cast<unsigned char>(
        (header.marker ? 0x80U : 0U) | header.payload_type)};
    write_u16_be(header.sequence_number, output.subspan(2, 2));
    write_u32_be(header.timestamp, output.subspan(4, 4));
    write_u32_be(header.ssrc, output.subspan(8, 4));
    return result<std::size_t>::success(rtp_fixed_header_bytes);
}

result<parsed_rtp_packet> parse_rtp_packet(
    const std::span<const std::byte> packet) noexcept {
    if (packet.size() < rtp_fixed_header_bytes) {
        return result<parsed_rtp_packet>::failure(
            make_error(error_code::malformed_packet, 0, packet.size()));
    }

    const auto first = std::to_integer<std::uint8_t>(packet[0]);
    if ((first >> 6U) != rtp_version) {
        return result<parsed_rtp_packet>::failure(
            make_error(error_code::malformed_packet, 0, 0));
    }

    constexpr std::uint8_t unsupported_flags_mask = 0x3f;
    if ((first & unsupported_flags_mask) != 0U) {
        return result<parsed_rtp_packet>::failure(
            make_error(error_code::unsupported_feature, 0, 0));
    }

    const auto second = std::to_integer<std::uint8_t>(packet[1]);
    rtp_header header;
    header.marker = (second & 0x80U) != 0U;
    header.payload_type = static_cast<std::uint8_t>(second & 0x7fU);
    header.sequence_number = read_u16_be(packet.subspan(2, 2));
    header.timestamp = read_u32_be(packet.subspan(4, 4));
    header.ssrc = read_u32_be(packet.subspan(8, 4));
    return result<parsed_rtp_packet>::success(
        {header, packet.subspan(rtp_fixed_header_bytes)});
}

} // namespace udp_rtp::rtp
