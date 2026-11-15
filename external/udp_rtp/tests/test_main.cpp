#include "test_support.hpp"
#include "rfc4175_packetizer_tests.hpp"
#include "rfc4175_receiver_tests.hpp"
#include "rtp_primitives_tests.hpp"
#include "rtp_integration_tests.hpp"
#include "sdp_tests.hpp"
#include "udp_diagnostic_tests.hpp"
#include "udp_tests.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/packet_size.hpp"
#include "udp_rtp/video/frame.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::tests::test_context;

void harness_self_test(test_context& context) {
    context.expect_true(true, "true condition passes");
    context.expect_equal(2 + 2, 4, "equal values pass");

    constexpr std::array bytes{
        std::byte{0x00}, std::byte{0x7f}, std::byte{0xff}};
    context.expect_bytes_equal(
        std::span<const std::byte>{bytes},
        std::span<const std::byte>{bytes},
        "equal byte spans pass");
    context.expect_error(
        udp_rtp::make_error(error_code::timeout),
        error_code::timeout,
        "expected error helper passes");
}

void result_representation_test(test_context& context) {
    const auto success = udp_rtp::result<int>::success(42);
    context.expect_true(success.has_value(), "success contains a value");
    context.expect_equal(success.value(), 42, "success preserves its value");
    context.expect_error(
        success.error_value(), error_code::none, "success has no error");

    const auto failure = udp_rtp::result<int>::failure(
        udp_rtp::make_error(error_code::malformed_packet, 7, 11));
    context.expect_true(!failure.has_value(), "failure has no value");
    context.expect_error(
        failure.error_value(),
        error_code::malformed_packet,
        "failure preserves its error code");
    context.expect_equal(
        failure.error_value().platform_code,
        7,
        "failure preserves a platform error");
    context.expect_equal(
        failure.error_value().detail_offset,
        std::size_t{11},
        "failure preserves a parse offset");
}

void packet_size_test(test_context& context) {
    udp_rtp::net::udp_packet_size_request udp_request;
    udp_request.family = udp_rtp::net::address_family::ipv4;
    udp_request.path_mtu_bytes = 1500;

    const auto udp_limits =
        udp_rtp::net::calculate_udp_packet_size_limits(udp_request);
    context.expect_true(udp_limits.has_value(), "IPv4 MTU sizing succeeds");
    context.expect_equal(
        udp_limits.value().max_ip_packet_bytes,
        std::size_t{1500},
        "no-fragment IP packet is bounded by path MTU");
    context.expect_equal(
        udp_limits.value().max_udp_datagram_bytes,
        std::size_t{1480},
        "UDP datagram includes the eight-byte UDP header");
    context.expect_equal(
        udp_limits.value().max_udp_payload_bytes,
        std::size_t{1472},
        "caller UDP payload subtracts IPv4 and UDP headers");

    udp_rtp::net::rfc4175_packet_size_request rfc_request;
    rfc_request.udp = udp_request;
    const auto rfc_limits =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(rfc_request);
    context.expect_true(rfc_limits.has_value(), "RFC 4175 sizing succeeds");
    context.expect_equal(
        rfc_limits.value().rfc4175_payload_header_bytes,
        std::size_t{8},
        "RFC 4175 overhead is extended sequence plus one line header");
    context.expect_equal(
        rfc_limits.value().max_video_data_bytes,
        std::size_t{1452},
        "video capacity is rounded down to a four-byte pgroup");
    context.expect_equal(
        rfc_limits.value().max_video_data_bytes % 4U,
        std::size_t{0},
        "packet sizing never splits a pgroup");

    rfc_request.scan_line_header_count =
        std::numeric_limits<std::size_t>::max();
    const auto overflow =
        udp_rtp::net::calculate_rfc4175_packet_size_limits(rfc_request);
    context.expect_error(
        overflow.error_value(),
        error_code::arithmetic_overflow,
        "header-count overflow is rejected");
}

udp_rtp::video::video_stream_format valid_format() {
    udp_rtp::video::video_stream_format format;
    format.width = 1920;
    format.height = 1080;
    format.frame_rate = {60'000, 1001};
    return format;
}

void video_configuration_test(test_context& context) {
    auto format = valid_format();
    const auto validation = udp_rtp::video::validate_video_stream_format(format);
    context.expect_true(validation.has_value(), "runtime video format is valid");

    const auto stride = udp_rtp::video::minimum_stride_bytes(format);
    context.expect_equal(
        stride.value(), std::size_t{3840}, "YUYV minimum stride is width * 2");
    const auto frame_bytes =
        udp_rtp::video::minimum_frame_buffer_bytes(format, stride.value());
    context.expect_equal(
        frame_bytes.value(),
        std::size_t{4'147'200},
        "frame storage accounts for runtime height and stride");

    format.width = 1919;
    const auto odd_width =
        udp_rtp::video::validate_video_stream_format(format);
    context.expect_error(
        odd_width.error_value(),
        error_code::unsupported_configuration,
        "YUYV width must be even");

    format = valid_format();
    format.frame_rate.denominator = 0;
    const auto invalid_rate =
        udp_rtp::video::validate_video_stream_format(format);
    context.expect_error(
        invalid_rate.error_value(),
        error_code::invalid_argument,
        "rational frame rate denominator must be nonzero");
}

} // namespace

int main() {
    const std::array base_test_cases{
        udp_rtp::tests::test_case{"test harness helpers", harness_self_test},
        udp_rtp::tests::test_case{
            "error and result representation", result_representation_test},
        udp_rtp::tests::test_case{"packet size arithmetic", packet_size_test},
        udp_rtp::tests::test_case{
            "video configuration", video_configuration_test},
    };
    const auto udp_cases = udp_rtp::tests::udp_test_cases();
    const auto udp_diagnostic_cases = udp_rtp::tests::udp_diagnostic_test_cases();
    const auto rtp_primitive_cases =
        udp_rtp::tests::rtp_primitives_test_cases();
    const auto packetizer_cases =
        udp_rtp::tests::rfc4175_packetizer_test_cases();
    const auto receiver_cases =
        udp_rtp::tests::rfc4175_receiver_test_cases();
    const auto sdp_cases = udp_rtp::tests::sdp_test_cases();
    const auto rtp_integration_cases = udp_rtp::tests::rtp_integration_test_cases();
    std::vector<udp_rtp::tests::test_case> test_cases;
    test_cases.reserve(base_test_cases.size() + udp_cases.size() +
                       udp_diagnostic_cases.size() + rtp_primitive_cases.size() +
                       packetizer_cases.size() + receiver_cases.size() +
                       sdp_cases.size() + rtp_integration_cases.size());
    test_cases.insert(test_cases.end(), base_test_cases.begin(), base_test_cases.end());
    test_cases.insert(test_cases.end(), udp_cases.begin(), udp_cases.end());
    test_cases.insert(test_cases.end(), udp_diagnostic_cases.begin(), udp_diagnostic_cases.end());
    test_cases.insert(test_cases.end(), rtp_primitive_cases.begin(), rtp_primitive_cases.end());
    test_cases.insert(test_cases.end(), packetizer_cases.begin(), packetizer_cases.end());
    test_cases.insert(test_cases.end(), receiver_cases.begin(), receiver_cases.end());
    test_cases.insert(test_cases.end(), sdp_cases.begin(), sdp_cases.end());
    test_cases.insert(test_cases.end(), rtp_integration_cases.begin(), rtp_integration_cases.end());
    return udp_rtp::tests::run_tests(test_cases);
}
