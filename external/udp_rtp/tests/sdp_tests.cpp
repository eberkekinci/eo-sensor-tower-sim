#include "sdp_tests.hpp"

#include <array>
#include <cstdint>
#include <string_view>

#include "udp_rtp/sdp/sdp.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::tests::test_context;

udp_rtp::sdp::session_description make_description() {
    udp_rtp::sdp::session_description description;
    description.media_port = 5004;
    description.payload_type = 112;
    description.format.width = 1280;
    description.format.height = 720;
    description.format.frame_rate = {60'000, 1001};
    description.format.configured_colorimetry =
        udp_rtp::video::colorimetry::bt709_2;
    description.format.configured_chroma_position = {1, 2};
    return description;
}

void generation_and_round_trip_test(test_context& context) {
    const auto description = make_description();
    const auto generated = udp_rtp::sdp::generate(description);
    context.expect_true(generated.has_value(), "valid SDP generates");
    if (!generated) {
        return;
    }
    constexpr std::string_view expected =
        "v=0\r\n"
        "o=- 0 0 IN IP4 127.0.0.1\r\n"
        "s=udp_rtp RFC 4175 video\r\n"
        "t=0 0\r\n"
        "m=video 5004 RTP/AVP 112\r\n"
        "a=rtpmap:112 raw/90000\r\n"
        "a=fmtp:112 sampling=YCbCr-4:2:2; width=1280; height=720; depth=8; "
        "colorimetry=BT709-2; chroma-position=1:2\r\n"
        "a=framerate:60000/1001\r\n";
    context.expect_equal(generated.value(), expected, "SDP generation is stable");

    const auto parsed = udp_rtp::sdp::parse(generated.value());
    context.expect_true(parsed.has_value(), "generated SDP parses");
    if (!parsed) {
        return;
    }
    context.expect_equal(parsed.value().media_port, std::uint16_t{5004},
        "media port round trips");
    context.expect_equal(parsed.value().payload_type, std::uint8_t{112},
        "dynamic payload type round trips");
    context.expect_equal(parsed.value().format.width, std::uint16_t{1280},
        "width round trips");
    context.expect_equal(parsed.value().format.height, std::uint16_t{720},
        "height round trips");
    context.expect_equal(parsed.value().format.frame_rate.numerator,
        std::uint32_t{60'000}, "rational frame-rate numerator round trips");
    context.expect_equal(parsed.value().format.frame_rate.denominator,
        std::uint32_t{1001}, "rational frame-rate denominator round trips");
    context.expect_equal(parsed.value().format.rtp_clock_rate, std::uint32_t{90'000},
        "RTP clock round trips");
    context.expect_true(parsed.value().format.configured_colorimetry.has_value(),
        "optional colorimetry round trips");
    context.expect_true(parsed.value().format.configured_chroma_position.has_value(),
        "optional chroma position round trips");
}

void whitespace_order_and_unknown_attribute_test(test_context& context) {
    constexpr std::string_view text =
        "v=0\n"
        "m= video\t 5006\tRTP/AVP\t 97 \n"
        "a=tool:ignored safely\n"
        "a=rtpmap: 97 RAW/90000\n"
        "a=fmtp: 97 depth=8 ; vendor-mode=anything ; height=1080 ; "
        "sampling=YCbCr-4:2:2 ; chroma-position= 0 : 0 ; width=1920\n"
        "a=framerate: 30000 / 1001 \n";
    const auto parsed = udp_rtp::sdp::parse(text);
    context.expect_true(parsed.has_value(),
        "whitespace, parameter order, and unknown attributes parse");
    if (!parsed) {
        return;
    }
    context.expect_equal(parsed.value().media_port, std::uint16_t{5006},
        "whitespace-separated media port parses");
    context.expect_equal(parsed.value().payload_type, std::uint8_t{97},
        "whitespace-separated payload type parses");
    context.expect_equal(parsed.value().format.width, std::uint16_t{1920},
        "reordered fmtp width parses");
    context.expect_equal(parsed.value().format.height, std::uint16_t{1080},
        "reordered fmtp height parses");
    context.expect_equal(parsed.value().format.frame_rate.numerator,
        std::uint32_t{30'000}, "whitespace rational numerator parses");
    context.expect_equal(parsed.value().format.frame_rate.denominator,
        std::uint32_t{1001}, "whitespace rational denominator parses");
    context.expect_equal(parsed.value().format.configured_chroma_position->cb,
        std::uint8_t{0}, "chroma Cb parses");
    context.expect_equal(parsed.value().format.configured_chroma_position->cr,
        std::uint8_t{0}, "chroma Cr parses");
}

void malformed_and_unsupported_sdp_test(test_context& context) {
    constexpr std::string_view baseline =
        "m=video 5004 RTP/AVP 112\n"
        "a=rtpmap:112 raw/90000\n"
        "a=fmtp:112 sampling=YCbCr-4:2:2; width=1280; height=720; depth=8\n"
        "a=framerate:25/1\n";
    context.expect_true(udp_rtp::sdp::parse(baseline).has_value(),
        "minimal required SDP subset parses");
    context.expect_error(
        udp_rtp::sdp::parse(
            "m=video 5004 RTP/AVP 112\n"
            "a=rtpmap:112 raw/90000\n"
            "a=fmtp:112 sampling=YCbCr-4:2:2; width=1279; height=720; depth=8\n"
            "a=framerate:25/1\n").error_value(),
        error_code::unsupported_configuration,
        "odd 4:2:2 widths are rejected");
    context.expect_error(
        udp_rtp::sdp::parse(
            "m=video 5004 RTP/AVP 112\n"
            "a=rtpmap:112 raw/90000\n"
            "a=fmtp:112 sampling=YCbCr-4:4:4; width=1280; height=720; depth=8\n"
            "a=framerate:25/1\n").error_value(),
        error_code::unsupported_configuration,
        "unsupported sampling is rejected");
    context.expect_error(
        udp_rtp::sdp::parse(
            "m=video 5004 RTP/AVP 112\n"
            "a=rtpmap:112 raw/90000\n"
            "a=fmtp:112 sampling=YCbCr-4:2:2; width=1280; height=720; depth=10\n"
            "a=framerate:25/1\n").error_value(),
        error_code::unsupported_configuration,
        "unsupported depth is rejected");
    context.expect_error(
        udp_rtp::sdp::parse(
            "m=video 5004 RTP/AVP 112\n"
            "a=rtpmap:112 raw/90000\n"
            "a=fmtp:112 sampling=YCbCr-4:2:2; width=1280; width=640; height=720; depth=8\n"
            "a=framerate:25/1\n").error_value(),
        error_code::malformed_packet,
        "duplicate required fmtp values are rejected");
    context.expect_error(
        udp_rtp::sdp::parse(
            "m=video 5004 RTP/AVP 112\n"
            "a=rtpmap:112 raw/90000\n"
            "a=fmtp:112 sampling=YCbCr-4:2:2; width=1280; height=720; depth=8\n"
            "a=framerate:60000/0\n").error_value(),
        error_code::invalid_argument,
        "zero rational denominator is rejected");
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> sdp_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"SDP generation and round trip", generation_and_round_trip_test},
        test_case{
            "SDP whitespace, parameter order, and unknown attributes",
            whitespace_order_and_unknown_attribute_test},
        test_case{"SDP malformed and unsupported values", malformed_and_unsupported_sdp_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
