#include "udp_rtp/rtp/rfc4175.hpp"

#include <limits>

namespace udp_rtp::rtp {
namespace {

void write_u16_be(
    const std::uint16_t value,
    const std::span<std::byte> output) noexcept {
    output[0] = std::byte{static_cast<unsigned char>(value >> 8U)};
    output[1] = std::byte{static_cast<unsigned char>(value)};
}

[[nodiscard]] std::uint16_t read_u16_be(
    const std::span<const std::byte> input) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(input[0]))
            << 8U) |
        static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(input[1]));
}

[[nodiscard]] bool add_would_overflow(
    const std::size_t left,
    const std::size_t right) noexcept {
    return left > std::numeric_limits<std::size_t>::max() - right;
}

[[nodiscard]] result<std::size_t> convert_pgroups(
    const std::span<const std::byte> input,
    const std::span<std::byte> output) noexcept {
    if ((input.size() % rfc4175_ycbcr_422_8_pgroup_bytes) != 0U) {
        return result<std::size_t>::failure(
            make_error(error_code::invalid_argument));
    }
    if (output.size() < input.size()) {
        return result<std::size_t>::failure(
            make_error(error_code::buffer_too_small, 0, output.size()));
    }

    for (std::size_t offset = 0; offset < input.size();
         offset += rfc4175_ycbcr_422_8_pgroup_bytes) {
        const auto first = input[offset];
        const auto second = input[offset + 1U];
        const auto third = input[offset + 2U];
        const auto fourth = input[offset + 3U];
        // The YUYV <-> Cb-Y-Cr-Y permutation is its own inverse.
        output[offset] = second;
        output[offset + 1U] = first;
        output[offset + 2U] = fourth;
        output[offset + 3U] = third;
    }
    return result<std::size_t>::success(input.size());
}

} // namespace

result<std::size_t> serialize_rfc4175_extended_sequence(
    const std::uint16_t high,
    const std::span<std::byte> output) noexcept {
    if (output.size() < rfc4175_extended_sequence_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::buffer_too_small, 0, output.size()));
    }
    write_u16_be(high, output.first(rfc4175_extended_sequence_bytes));
    return result<std::size_t>::success(rfc4175_extended_sequence_bytes);
}

result<std::uint16_t> parse_rfc4175_extended_sequence(
    const std::span<const std::byte> input) noexcept {
    if (input.size() < rfc4175_extended_sequence_bytes) {
        return result<std::uint16_t>::failure(
            make_error(error_code::malformed_packet, 0, input.size()));
    }
    return result<std::uint16_t>::success(
        read_u16_be(input.first(rfc4175_extended_sequence_bytes)));
}

result<std::size_t> serialize_rfc4175_scan_line_header(
    const rfc4175_scan_line_header& header,
    const std::span<std::byte> output) noexcept {
    if (header.line_number > rfc4175_max_coordinate ||
        header.pixel_offset > rfc4175_max_coordinate) {
        return result<std::size_t>::failure(
            make_error(error_code::invalid_argument));
    }
    if (output.size() < rfc4175_scan_line_header_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::buffer_too_small, 0, output.size()));
    }

    const auto line_field = static_cast<std::uint16_t>(
        header.line_number | (header.field_identification ? 0x8000U : 0U));
    const auto offset_field = static_cast<std::uint16_t>(
        header.pixel_offset | (header.continuation ? 0x8000U : 0U));
    write_u16_be(header.length_bytes, output.subspan(0, 2));
    write_u16_be(line_field, output.subspan(2, 2));
    write_u16_be(offset_field, output.subspan(4, 2));
    return result<std::size_t>::success(rfc4175_scan_line_header_bytes);
}

result<rfc4175_scan_line_header> parse_rfc4175_scan_line_header(
    const std::span<const std::byte> input) noexcept {
    if (input.size() < rfc4175_scan_line_header_bytes) {
        return result<rfc4175_scan_line_header>::failure(
            make_error(error_code::malformed_packet, 0, input.size()));
    }

    const auto line_field = read_u16_be(input.subspan(2, 2));
    const auto offset_field = read_u16_be(input.subspan(4, 2));
    return result<rfc4175_scan_line_header>::success(
        {read_u16_be(input.subspan(0, 2)),
         static_cast<std::uint16_t>(line_field & 0x7fffU),
         (line_field & 0x8000U) != 0U,
         static_cast<std::uint16_t>(offset_field & 0x7fffU),
         (offset_field & 0x8000U) != 0U});
}

result<void> validate_progressive_ycbcr_422_8_scan_line_header(
    const rfc4175_scan_line_header& header) noexcept {
    if (header.field_identification || header.length_bytes == 0 ||
        (header.length_bytes % rfc4175_ycbcr_422_8_pgroup_bytes) != 0U ||
        (header.pixel_offset % rfc4175_ycbcr_422_8_pgroup_pixels) != 0U ||
        header.line_number > rfc4175_max_coordinate ||
        header.pixel_offset > rfc4175_max_coordinate) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    return result<void>::success();
}

result<std::size_t> serialize_rfc4175_payload_headers(
    const std::uint16_t extended_sequence_high_value,
    const std::span<const rfc4175_scan_line_header> scan_line_headers,
    const std::span<std::byte> output) noexcept {
    if (scan_line_headers.empty()) {
        return result<std::size_t>::failure(
            make_error(error_code::invalid_argument));
    }
    if (scan_line_headers.size() >
        (std::numeric_limits<std::size_t>::max() -
         rfc4175_extended_sequence_bytes) /
            rfc4175_scan_line_header_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::arithmetic_overflow));
    }
    const auto required_bytes = rfc4175_extended_sequence_bytes +
        scan_line_headers.size() * rfc4175_scan_line_header_bytes;
    if (output.size() < required_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::buffer_too_small, 0, output.size()));
    }

    static_cast<void>(serialize_rfc4175_extended_sequence(
        extended_sequence_high_value,
        output.first(rfc4175_extended_sequence_bytes)));
    for (std::size_t index = 0; index < scan_line_headers.size(); ++index) {
        const auto expected_continuation = index + 1U < scan_line_headers.size();
        if (scan_line_headers[index].continuation != expected_continuation) {
            return result<std::size_t>::failure(
                make_error(error_code::invalid_argument, 0, index));
        }
        const auto offset = rfc4175_extended_sequence_bytes +
            index * rfc4175_scan_line_header_bytes;
        const auto serialized = serialize_rfc4175_scan_line_header(
            scan_line_headers[index],
            output.subspan(offset, rfc4175_scan_line_header_bytes));
        if (!serialized) {
            return result<std::size_t>::failure(serialized.error_value());
        }
    }
    return result<std::size_t>::success(required_bytes);
}

result<parsed_rfc4175_payload_header> parse_rfc4175_payload_header(
    const std::span<const std::byte> payload,
    const std::span<rfc4175_scan_line_header> scan_line_headers) noexcept {
    const auto extended = parse_rfc4175_extended_sequence(payload);
    if (!extended) {
        return result<parsed_rfc4175_payload_header>::failure(
            extended.error_value());
    }

    std::size_t offset = rfc4175_extended_sequence_bytes;
    std::size_t header_count = 0;
    std::size_t video_data_bytes = 0;
    while (true) {
        if (payload.size() - offset < rfc4175_scan_line_header_bytes) {
            return result<parsed_rfc4175_payload_header>::failure(
                make_error(error_code::malformed_packet, 0, offset));
        }
        if (header_count >= scan_line_headers.size()) {
            return result<parsed_rfc4175_payload_header>::failure(
                make_error(error_code::buffer_too_small, 0, offset));
        }

        const auto parsed = parse_rfc4175_scan_line_header(
            payload.subspan(offset, rfc4175_scan_line_header_bytes));
        if (!parsed) {
            return result<parsed_rfc4175_payload_header>::failure(
                parsed.error_value());
        }
        scan_line_headers[header_count] = parsed.value();
        if (add_would_overflow(
                video_data_bytes,
                static_cast<std::size_t>(parsed.value().length_bytes))) {
            return result<parsed_rfc4175_payload_header>::failure(
                make_error(error_code::arithmetic_overflow, 0, offset));
        }
        video_data_bytes += parsed.value().length_bytes;
        ++header_count;
        offset += rfc4175_scan_line_header_bytes;
        if (!parsed.value().continuation) {
            break;
        }
    }

    if (video_data_bytes != payload.size() - offset) {
        return result<parsed_rfc4175_payload_header>::failure(
            make_error(error_code::malformed_packet, 0, offset));
    }
    return result<parsed_rfc4175_payload_header>::success(
        {extended.value(), header_count, offset, video_data_bytes});
}

result<std::size_t> convert_yuyv_422_8_to_rfc4175(
    const std::span<const std::byte> yuyv,
    const std::span<std::byte> wire) noexcept {
    return convert_pgroups(yuyv, wire);
}

result<std::size_t> convert_rfc4175_422_8_to_yuyv(
    const std::span<const std::byte> wire,
    const std::span<std::byte> yuyv) noexcept {
    return convert_pgroups(wire, yuyv);
}

} // namespace udp_rtp::rtp
