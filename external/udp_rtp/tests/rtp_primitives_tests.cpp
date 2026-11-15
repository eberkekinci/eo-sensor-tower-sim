#include "rtp_primitives_tests.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "udp_rtp/net/packet_size.hpp"
#include "udp_rtp/rtp/rfc4175.hpp"
#include "udp_rtp/rtp/rtp_header.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::tests::test_context;

void rtp_exact_vector_test(test_context& context) {
    udp_rtp::rtp::rtp_header header;
    header.marker = true;
    header.payload_type = 112;
    header.sequence_number = 0x1234;
    header.timestamp = 0x89abcdef;
    header.ssrc = 0x10203040;

    std::array<std::byte, udp_rtp::rtp::rtp_fixed_header_bytes> serialized{};
    const auto result = udp_rtp::rtp::serialize_rtp_header(header, serialized);
    context.expect_true(result.has_value(), "RTP header serializes");
    if (!result) {
        return;
    }
    context.expect_equal(
        result.value(),
        udp_rtp::rtp::rtp_fixed_header_bytes,
        "RTP serializer reports twelve bytes");

    constexpr std::array expected{
        std::byte{0x80}, std::byte{0xf0}, std::byte{0x12}, std::byte{0x34},
        std::byte{0x89}, std::byte{0xab}, std::byte{0xcd}, std::byte{0xef},
        std::byte{0x10}, std::byte{0x20}, std::byte{0x30}, std::byte{0x40}};
    context.expect_bytes_equal(serialized, expected, "RTP bytes are exact big-endian wire order");

    constexpr std::array packet{
        std::byte{0x80}, std::byte{0xf0}, std::byte{0x12}, std::byte{0x34},
        std::byte{0x89}, std::byte{0xab}, std::byte{0xcd}, std::byte{0xef},
        std::byte{0x10}, std::byte{0x20}, std::byte{0x30}, std::byte{0x40},
        std::byte{0xde}, std::byte{0xad}};
    const auto parsed = udp_rtp::rtp::parse_rtp_packet(packet);
    context.expect_true(parsed.has_value(), "known RTP packet parses");
    if (!parsed) {
        return;
    }
    context.expect_true(parsed.value().header.marker, "marker bit parses");
    context.expect_equal(parsed.value().header.payload_type, std::uint8_t{112}, "payload type parses");
    context.expect_equal(parsed.value().header.sequence_number, std::uint16_t{0x1234}, "sequence parses");
    context.expect_equal(parsed.value().header.timestamp, std::uint32_t{0x89abcdef}, "timestamp parses");
    context.expect_equal(parsed.value().header.ssrc, std::uint32_t{0x10203040}, "SSRC parses");
    constexpr std::array expected_payload{std::byte{0xde}, std::byte{0xad}};
    context.expect_bytes_equal(parsed.value().payload, expected_payload, "RTP payload span excludes header");
}

void rtp_validation_and_wrap_test(test_context& context) {
    std::array<std::byte, udp_rtp::rtp::rtp_fixed_header_bytes> packet{};
    packet[0] = std::byte{0x80};

    const auto too_short = udp_rtp::rtp::parse_rtp_packet(
        std::span<const std::byte>{packet}.first(packet.size() - 1U));
    context.expect_error(too_short.error_value(), error_code::malformed_packet, "short RTP packet is rejected");

    packet[0] = std::byte{0x40};
    const auto invalid_version = udp_rtp::rtp::parse_rtp_packet(packet);
    context.expect_error(invalid_version.error_value(), error_code::malformed_packet, "non-v2 RTP packet is rejected");

    for (const auto unsupported_first_byte :
         {std::byte{0xa0}, std::byte{0x90}, std::byte{0x81}, std::byte{0xb1}}) {
        packet[0] = unsupported_first_byte;
        const auto unsupported = udp_rtp::rtp::parse_rtp_packet(packet);
        context.expect_error(
            unsupported.error_value(),
            error_code::unsupported_feature,
            "padding, extensions, and CSRCs are explicitly unsupported");
    }

    udp_rtp::rtp::rtp_header invalid_payload_type;
    invalid_payload_type.payload_type = 128;
    const auto invalid_pt =
        udp_rtp::rtp::serialize_rtp_header(invalid_payload_type, packet);
    context.expect_error(invalid_pt.error_value(), error_code::invalid_argument, "payload type is seven bits");

    std::array<std::byte, 11> small_output{};
    const auto small =
        udp_rtp::rtp::serialize_rtp_header({}, small_output);
    context.expect_error(small.error_value(), error_code::buffer_too_small, "small RTP output is rejected");

    context.expect_equal(
        udp_rtp::rtp::next_rtp_sequence_number(0xffffU),
        std::uint16_t{0},
        "16-bit RTP sequence wraps to zero");

    udp_rtp::rtp::rtp_header boundary_header;
    boundary_header.payload_type = 127;
    boundary_header.sequence_number = 0xffff;
    boundary_header.timestamp = 0xffffffff;
    boundary_header.ssrc = 0xffffffff;
    const auto boundary =
        udp_rtp::rtp::serialize_rtp_header(boundary_header, packet);
    context.expect_true(boundary.has_value(), "maximum fixed RTP fields serialize");
    const auto parsed_boundary = udp_rtp::rtp::parse_rtp_packet(packet);
    context.expect_true(parsed_boundary.has_value(), "maximum fixed RTP fields parse");
    if (parsed_boundary) {
        context.expect_equal(parsed_boundary.value().header.payload_type, std::uint8_t{127}, "maximum PT round trips");
        context.expect_equal(parsed_boundary.value().header.sequence_number, std::uint16_t{0xffff}, "maximum sequence round trips");
        context.expect_equal(parsed_boundary.value().header.timestamp, std::uint32_t{0xffffffff}, "maximum timestamp round trips");
        context.expect_equal(parsed_boundary.value().header.ssrc, std::uint32_t{0xffffffff}, "maximum SSRC round trips");
    }
}

void extended_sequence_test(test_context& context) {
    std::array<std::byte, 2> bytes{};
    const auto serialized =
        udp_rtp::rtp::serialize_rfc4175_extended_sequence(0xbeef, bytes);
    context.expect_true(serialized.has_value(), "extended sequence high word serializes");
    constexpr std::array expected{std::byte{0xbe}, std::byte{0xef}};
    context.expect_bytes_equal(bytes, expected, "extended sequence is big-endian");

    const auto parsed = udp_rtp::rtp::parse_rfc4175_extended_sequence(bytes);
    context.expect_true(parsed.has_value(), "extended sequence high word parses");
    if (parsed) {
        context.expect_equal(parsed.value(), std::uint16_t{0xbeef}, "extended sequence value round trips");
    }

    context.expect_equal(
        udp_rtp::rtp::compose_extended_sequence_number(0x1234, 0xabcd),
        std::uint32_t{0x1234abcd},
        "high and low words compose an effective sequence");
    context.expect_equal(
        udp_rtp::rtp::extended_sequence_high(0x1234abcd),
        std::uint16_t{0x1234},
        "effective sequence exposes its high word");
    context.expect_equal(
        udp_rtp::rtp::extended_sequence_low(0x1234abcd),
        std::uint16_t{0xabcd},
        "effective sequence exposes its RTP low word");
    context.expect_equal(
        udp_rtp::rtp::next_extended_sequence_number(0x0000ffff),
        std::uint32_t{0x00010000},
        "effective sequence carries across the RTP low word");
    context.expect_equal(
        udp_rtp::rtp::next_extended_sequence_number(0xffffffff),
        std::uint32_t{0},
        "32-bit effective sequence wraps to zero");

    const std::span<const std::byte> one_byte =
        std::span<const std::byte>{bytes}.first(1);
    const auto truncated =
        udp_rtp::rtp::parse_rfc4175_extended_sequence(one_byte);
    context.expect_error(truncated.error_value(), error_code::malformed_packet, "truncated extended sequence is rejected");
}

void scan_line_header_vector_test(test_context& context) {
    const udp_rtp::rtp::rfc4175_scan_line_header header{
        0x0124, 0x2345, true, 0x0678, true};
    std::array<std::byte, udp_rtp::rtp::rfc4175_scan_line_header_bytes> bytes{};
    const auto serialized =
        udp_rtp::rtp::serialize_rfc4175_scan_line_header(header, bytes);
    context.expect_true(serialized.has_value(), "scan-line header serializes");
    constexpr std::array expected{
        std::byte{0x01}, std::byte{0x24}, std::byte{0xa3},
        std::byte{0x45}, std::byte{0x86}, std::byte{0x78}};
    context.expect_bytes_equal(bytes, expected, "scan-line header bit fields are exact");

    const auto parsed =
        udp_rtp::rtp::parse_rfc4175_scan_line_header(expected);
    context.expect_true(parsed.has_value(), "known scan-line vector parses");
    if (!parsed) {
        return;
    }
    context.expect_equal(parsed.value().length_bytes, std::uint16_t{0x0124}, "line length parses");
    context.expect_equal(parsed.value().line_number, std::uint16_t{0x2345}, "15-bit line number parses");
    context.expect_true(parsed.value().field_identification, "field bit parses");
    context.expect_equal(parsed.value().pixel_offset, std::uint16_t{0x0678}, "15-bit pixel offset parses");
    context.expect_true(parsed.value().continuation, "continuation bit parses");
}

void scan_line_header_validation_test(test_context& context) {
    udp_rtp::rtp::rfc4175_scan_line_header header{4, 0, false, 0, false};
    context.expect_true(
        udp_rtp::rtp::validate_progressive_ycbcr_422_8_scan_line_header(header).has_value(),
        "aligned progressive 4:2:2 line header is valid");

    header.length_bytes = 2;
    context.expect_error(
        udp_rtp::rtp::validate_progressive_ycbcr_422_8_scan_line_header(header).error_value(),
        error_code::malformed_packet,
        "line length must contain whole four-byte pgroups");
    header.length_bytes = 4;
    header.pixel_offset = 1;
    context.expect_error(
        udp_rtp::rtp::validate_progressive_ycbcr_422_8_scan_line_header(header).error_value(),
        error_code::malformed_packet,
        "pixel offset must align to the two-pixel pgroup");
    header.pixel_offset = 0;
    header.field_identification = true;
    context.expect_error(
        udp_rtp::rtp::validate_progressive_ycbcr_422_8_scan_line_header(header).error_value(),
        error_code::malformed_packet,
        "progressive mode rejects the field bit");
    header.field_identification = false;
    header.length_bytes = 0;
    context.expect_error(
        udp_rtp::rtp::validate_progressive_ycbcr_422_8_scan_line_header(header).error_value(),
        error_code::malformed_packet,
        "empty scan-line fragment is rejected");

    header.length_bytes = 4;
    header.line_number = 0x8000;
    std::array<std::byte, 6> output{};
    const auto invalid_line =
        udp_rtp::rtp::serialize_rfc4175_scan_line_header(header, output);
    context.expect_error(invalid_line.error_value(), error_code::invalid_argument, "line number is limited to 15 bits");
    header.line_number = 0;
    header.pixel_offset = 0x8000;
    const auto invalid_offset =
        udp_rtp::rtp::serialize_rfc4175_scan_line_header(header, output);
    context.expect_error(invalid_offset.error_value(), error_code::invalid_argument, "pixel offset is limited to 15 bits");

    const auto truncated = udp_rtp::rtp::parse_rfc4175_scan_line_header(
        std::span<const std::byte>{output}.first(5));
    context.expect_error(truncated.error_value(), error_code::malformed_packet, "truncated scan-line header is rejected");
}

void payload_header_chain_test(test_context& context) {
    constexpr std::array headers{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 1, false, 0, true},
        udp_rtp::rtp::rfc4175_scan_line_header{8, 2, false, 2, false}};
    std::array<std::byte, 14> serialized{};
    const auto serialized_result =
        udp_rtp::rtp::serialize_rfc4175_payload_headers(0x1234, headers, serialized);
    context.expect_true(serialized_result.has_value(), "continued payload headers serialize");

    constexpr std::array expected_headers{
        std::byte{0x12}, std::byte{0x34},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x01},
        std::byte{0x80}, std::byte{0x00},
        std::byte{0x00}, std::byte{0x08}, std::byte{0x00}, std::byte{0x02},
        std::byte{0x00}, std::byte{0x02}};
    context.expect_bytes_equal(serialized, expected_headers, "continued header chain bytes are exact");

    constexpr std::array payload{
        std::byte{0x12}, std::byte{0x34},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x01},
        std::byte{0x80}, std::byte{0x00},
        std::byte{0x00}, std::byte{0x08}, std::byte{0x00}, std::byte{0x02},
        std::byte{0x00}, std::byte{0x02},
        std::byte{0x10}, std::byte{0x11}, std::byte{0x12}, std::byte{0x13},
        std::byte{0x20}, std::byte{0x21}, std::byte{0x22}, std::byte{0x23},
        std::byte{0x24}, std::byte{0x25}, std::byte{0x26}, std::byte{0x27}};
    std::array<udp_rtp::rtp::rfc4175_scan_line_header, 2> parsed_headers{};
    const auto parsed = udp_rtp::rtp::parse_rfc4175_payload_header(
        payload, parsed_headers);
    context.expect_true(parsed.has_value(), "continued payload header chain parses");
    if (!parsed) {
        return;
    }
    context.expect_equal(parsed.value().extended_sequence_high, std::uint16_t{0x1234}, "chain exposes extended sequence high word");
    context.expect_equal(parsed.value().scan_line_header_count, std::size_t{2}, "chain reports two line headers");
    context.expect_equal(parsed.value().payload_header_bytes, std::size_t{14}, "chain reports header byte count");
    context.expect_equal(parsed.value().video_data_bytes, std::size_t{12}, "chain validates declared video byte count");
    context.expect_true(parsed_headers[0].continuation, "first header continues");
    context.expect_true(!parsed_headers[1].continuation, "last header terminates chain");
}

void payload_header_chain_rejection_test(test_context& context) {
    constexpr std::array truncated_chain{
        std::byte{0x00}, std::byte{0x01},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x01},
        std::byte{0x80}, std::byte{0x00},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x02},
        std::byte{0x00}};
    std::array<udp_rtp::rtp::rfc4175_scan_line_header, 2> parsed_headers{};
    const auto truncated = udp_rtp::rtp::parse_rfc4175_payload_header(
        truncated_chain, parsed_headers);
    context.expect_error(truncated.error_value(), error_code::malformed_packet, "truncated continuation chain is rejected");

    constexpr std::array length_mismatch{
        std::byte{0x00}, std::byte{0x01},
        std::byte{0x00}, std::byte{0x08}, std::byte{0x00}, std::byte{0x01},
        std::byte{0x00}, std::byte{0x00},
        std::byte{0x10}, std::byte{0x11}, std::byte{0x12}, std::byte{0x13}};
    const auto mismatch = udp_rtp::rtp::parse_rfc4175_payload_header(
        length_mismatch, parsed_headers);
    context.expect_error(mismatch.error_value(), error_code::malformed_packet, "declared line data beyond packet is rejected");

    std::array<udp_rtp::rtp::rfc4175_scan_line_header, 1> one_header{};
    constexpr std::array valid_two_headers{
        std::byte{0x00}, std::byte{0x01},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x01},
        std::byte{0x80}, std::byte{0x00},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x02},
        std::byte{0x00}, std::byte{0x00},
        std::byte{0x10}, std::byte{0x11}, std::byte{0x12}, std::byte{0x13},
        std::byte{0x20}, std::byte{0x21}, std::byte{0x22}, std::byte{0x23}};
    const auto insufficient_output =
        udp_rtp::rtp::parse_rfc4175_payload_header(valid_two_headers, one_header);
    context.expect_error(insufficient_output.error_value(), error_code::buffer_too_small, "caller bounds continuation-chain storage");

    constexpr std::array noncanonical_headers{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 1, false, 0, false},
        udp_rtp::rtp::rfc4175_scan_line_header{4, 2, false, 0, false}};
    std::array<std::byte, 14> output{};
    const auto noncanonical = udp_rtp::rtp::serialize_rfc4175_payload_headers(
        0, noncanonical_headers, output);
    context.expect_error(noncanonical.error_value(), error_code::invalid_argument, "serializer enforces continuation-chain shape");

    const std::span<const udp_rtp::rtp::rfc4175_scan_line_header> empty_headers;
    const auto empty = udp_rtp::rtp::serialize_rfc4175_payload_headers(
        0, empty_headers, output);
    context.expect_error(empty.error_value(), error_code::invalid_argument, "payload requires at least one line header");
}

void pgroup_conversion_test(test_context& context) {
    constexpr std::array yuyv{
        std::byte{0x10}, std::byte{0x20}, std::byte{0x30}, std::byte{0x40},
        std::byte{0x50}, std::byte{0x60}, std::byte{0x70}, std::byte{0x80}};
    constexpr std::array expected_wire{
        std::byte{0x20}, std::byte{0x10}, std::byte{0x40}, std::byte{0x30},
        std::byte{0x60}, std::byte{0x50}, std::byte{0x80}, std::byte{0x70}};
    std::array<std::byte, yuyv.size()> wire{};
    const auto converted =
        udp_rtp::rtp::convert_yuyv_422_8_to_rfc4175(yuyv, wire);
    context.expect_true(converted.has_value(), "YUYV pgroups convert to wire order");
    context.expect_bytes_equal(wire, expected_wire, "YUYV Y-Cb-Y-Cr becomes Cb-Y-Cr-Y");

    std::array<std::byte, yuyv.size()> restored{};
    const auto reversed =
        udp_rtp::rtp::convert_rfc4175_422_8_to_yuyv(wire, restored);
    context.expect_true(reversed.has_value(), "wire pgroups convert to YUYV");
    context.expect_bytes_equal(restored, yuyv, "reverse conversion exactly restores YUYV");

    auto in_place = yuyv;
    const auto in_place_result = udp_rtp::rtp::convert_yuyv_422_8_to_rfc4175(
        in_place, in_place);
    context.expect_true(in_place_result.has_value(), "pgroup conversion supports an in-place span");
    context.expect_bytes_equal(in_place, expected_wire, "in-place conversion preserves every sample");

    constexpr std::array<std::byte, 3> partial_pgroup{};
    std::array<std::byte, 3> partial_output{};
    const auto unaligned = udp_rtp::rtp::convert_yuyv_422_8_to_rfc4175(
        partial_pgroup, partial_output);
    context.expect_error(unaligned.error_value(), error_code::invalid_argument, "partial pgroup is rejected");

    std::array<std::byte, 4> small_output{};
    const auto too_small = udp_rtp::rtp::convert_yuyv_422_8_to_rfc4175(
        yuyv, small_output);
    context.expect_error(too_small.error_value(), error_code::buffer_too_small, "conversion checks destination bounds");
}

void rfc4175_packet_sizing_test(test_context& context) {
    udp_rtp::net::rfc4175_packet_size_request request;
    request.udp.family = udp_rtp::net::address_family::ipv4;
    request.udp.path_mtu_bytes = 1500;

    const auto standard =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_true(standard.has_value(), "1500-byte MTU RTP sizing succeeds");
    if (standard) {
        context.expect_equal(standard.value().max_rtp_packet_bytes, std::size_t{1472}, "RTP packet fits IPv4 UDP payload ceiling");
        context.expect_equal(standard.value().rfc4175_payload_header_bytes, std::size_t{8}, "one-line RFC 4175 header uses eight bytes");
        context.expect_equal(standard.value().max_video_data_bytes, std::size_t{1452}, "1500 MTU leaves pgroup-aligned video capacity");
    }

    request.udp.path_mtu_bytes = 9000;
    const auto jumbo =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_true(jumbo.has_value(), "9000-byte MTU RTP sizing succeeds");
    if (jumbo) {
        context.expect_equal(jumbo.value().max_rtp_packet_bytes, std::size_t{8972}, "jumbo RTP packet respects IP and UDP overhead");
        context.expect_equal(jumbo.value().max_video_data_bytes, std::size_t{8952}, "jumbo video capacity subtracts all headers");
    }

    request.udp.path_mtu_bytes = 1500;
    request.scan_line_header_count = 2;
    const auto two_lines =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_true(two_lines.has_value(), "two-line sizing succeeds");
    if (two_lines) {
        context.expect_equal(two_lines.value().rfc4175_payload_header_bytes, std::size_t{14}, "two line headers add twelve bytes after extension");
        context.expect_equal(two_lines.value().max_video_data_bytes, std::size_t{1444}, "two-line capacity rounds down to a whole pgroup");
    }

    request.udp.path_mtu_bytes = 40;
    request.scan_line_header_count = 1;
    const auto underflow =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_error(underflow.error_value(), error_code::datagram_too_large, "headers larger than UDP payload are rejected before subtraction");

    request.udp.path_mtu_bytes = 1500;
    request.scan_line_header_count = std::numeric_limits<std::size_t>::max();
    const auto multiply_overflow =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_error(multiply_overflow.error_value(), error_code::arithmetic_overflow, "line-header multiplication overflow is rejected");

    request.scan_line_header_count = 1;
    request.extended_sequence_bytes = std::numeric_limits<std::size_t>::max();
    const auto addition_overflow =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(request);
    context.expect_error(addition_overflow.error_value(), error_code::arithmetic_overflow, "payload-header addition overflow is rejected");
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> rtp_primitives_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"RTP exact byte vector", rtp_exact_vector_test},
        test_case{"RTP validation and wrap", rtp_validation_and_wrap_test},
        test_case{"RFC 4175 extended sequence", extended_sequence_test},
        test_case{"RFC 4175 scan-line vector", scan_line_header_vector_test},
        test_case{"RFC 4175 scan-line validation", scan_line_header_validation_test},
        test_case{"RFC 4175 payload header chain", payload_header_chain_test},
        test_case{"RFC 4175 malformed header chains", payload_header_chain_rejection_test},
        test_case{"RFC 4175 pgroup conversion", pgroup_conversion_test},
        test_case{"RFC 4175 packet sizing", rfc4175_packet_sizing_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
