#include "rtp_integration_tests.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <thread>
#include <vector>

#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"
#include "udp_rtp/rtp/rfc4175_udp.hpp"
#include "udp_rtp/video/test_pattern.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::net::address_family;
using udp_rtp::net::udp_receiver;
using udp_rtp::net::udp_receiver_config;
using udp_rtp::net::udp_sender;
using udp_rtp::net::udp_sender_config;
using udp_rtp::tests::test_context;

udp_rtp::video::video_stream_format make_format(
    const std::uint16_t width, const std::uint16_t height,
    const std::uint32_t numerator, const std::uint32_t denominator) {
    udp_rtp::video::video_stream_format format;
    format.width = width;
    format.height = height;
    format.frame_rate = {numerator, denominator};
    return format;
}

class copied_frame_sink final : public udp_rtp::rtp::frame_sink {
public:
    [[nodiscard]] udp_rtp::result<void> deliver(
        const udp_rtp::rtp::received_video_frame& frame) noexcept override {
        try {
            frame_bytes.assign(frame.frame.data.begin(), frame.frame.data.end());
            complete = frame.complete;
            ++frame_count;
            return udp_rtp::result<void>::success();
        } catch (const std::bad_alloc&) {
            return udp_rtp::result<void>::failure(
                udp_rtp::make_error(error_code::platform_error));
        }
    }

    std::vector<std::byte> frame_bytes;
    std::size_t frame_count{0};
    bool complete{false};
};

class loopback_sink final : public udp_rtp::rtp::packet_sink {
public:
    loopback_sink(udp_rtp::net::udp_sender& sender,
                  udp_rtp::net::udp_receiver& udp_receiver,
                  udp_rtp::rtp::rfc4175_receiver& receiver,
                  udp_rtp::rtp::frame_sink& frame_sink)
        : sender_sink_(sender), udp_receiver_(udp_receiver), receiver_(receiver),
          frame_sink_(frame_sink) {}

    [[nodiscard]] udp_rtp::result<void> emit(
        const std::span<const std::byte> packet) noexcept override {
        const auto sent = sender_sink_.emit(packet);
        if (!sent) {
            return sent;
        }
        const auto received = udp_rtp::rtp::receive_rfc4175_udp_packet(
            udp_receiver_, packet_buffer_, receiver_, frame_sink_);
        if (!received) {
            return udp_rtp::result<void>::failure(received.error_value());
        }
        return udp_rtp::result<void>::success();
    }

private:
    udp_rtp::rtp::rfc4175_udp_sender_sink sender_sink_;
    udp_rtp::net::udp_receiver& udp_receiver_;
    udp_rtp::rtp::rfc4175_receiver& receiver_;
    udp_rtp::rtp::frame_sink& frame_sink_;
    std::array<std::byte, 65'507> packet_buffer_{};
};

void loopback_frame_test(test_context& context,
                         const udp_rtp::video::video_stream_format& format,
                         const std::size_t path_mtu) {
    const auto stride = udp_rtp::video::minimum_stride_bytes(format);
    context.expect_true(stride.has_value(), "integration frame stride is valid");
    if (!stride) { return; }
    const auto size = udp_rtp::video::minimum_frame_buffer_bytes(format, stride.value());
    context.expect_true(size.has_value(), "integration frame size is valid");
    if (!size) { return; }
    std::vector<std::byte> source(size.value());
    const udp_rtp::video::frame_view mutable_view{source, stride.value(), format};
    context.expect_true(udp_rtp::video::generate_position_test_pattern(mutable_view).has_value(),
                        "deterministic integration pattern generates");

    udp_receiver udp_receiver;
    udp_receiver_config udp_receiver_config;
    udp_receiver_config.local_endpoint = {address_family::ipv4, "127.0.0.1", 0};
    udp_receiver_config.socket.receive_wait = {
        udp_rtp::net::wait_mode::timeout, std::chrono::milliseconds{500}};
    udp_receiver_config.socket.receive_buffer_bytes = 1U << 20U;
    const auto receiver_open = udp_receiver.open(udp_receiver_config);
    context.expect_true(receiver_open.has_value(), "RTP loopback UDP receiver opens");
    if (!receiver_open) { return; }

    udp_sender udp_sender;
    udp_sender_config udp_sender_config;
    udp_sender_config.destination = udp_receiver.local_endpoint();
    udp_sender_config.socket.path_mtu_bytes = path_mtu;
    const auto sender_open = udp_sender.open(udp_sender_config);
    context.expect_true(sender_open.has_value(), "RTP loopback UDP sender opens");
    if (!sender_open) { return; }

    udp_rtp::rtp::rfc4175_receiver_config rtp_receiver_config;
    rtp_receiver_config.payload_type = 112;
    rtp_receiver_config.expected_ssrc = 0x41750001U;
    rtp_receiver_config.format = format;
    rtp_receiver_config.reorder_window_packets = 512;
    rtp_receiver_config.max_packet_bytes = 65'507;
    udp_rtp::rtp::rfc4175_receiver rtp_receiver;
    context.expect_true(rtp_receiver.configure(rtp_receiver_config).has_value(),
                        "RTP reassembler configures");
    copied_frame_sink frame_sink;
    udp_rtp::rtp::rfc4175_packetizer_config packetizer_config;
    packetizer_config.payload_type = 112;
    packetizer_config.ssrc = 0x41750001U;
    packetizer_config.packet_size.path_mtu_bytes = path_mtu;
    udp_rtp::rtp::rfc4175_packetizer packetizer;
    context.expect_true(packetizer.configure(packetizer_config, format).has_value(),
                        "RTP loopback packetizer configures");
    loopback_sink packet_sink(udp_sender, udp_receiver, rtp_receiver, frame_sink);
    const udp_rtp::video::const_frame_view frame{source, stride.value(), format};
    context.expect_true(packetizer.packetize(frame, packet_sink).has_value(),
                        "RTP frame travels through real UDP loopback");
    context.expect_equal(frame_sink.frame_count, std::size_t{1},
                         "loopback delivers one reconstructed frame");
    context.expect_true(frame_sink.complete, "loopback frame is complete");
    if (frame_sink.frame_count == 1) {
        context.expect_bytes_equal(frame_sink.frame_bytes, source,
                                   "loopback frame reconstructs byte-identically as YUYV");
        const udp_rtp::video::const_frame_view received_view{
            frame_sink.frame_bytes, stride.value(), format};
        const auto verified = udp_rtp::video::verify_position_test_pattern(received_view);
        context.expect_true(verified.has_value() && verified.value(),
                            "loopback frame retains deterministic pattern");
    }
}

void rtp_loopback_resolution_and_rate_test(test_context& context) {
    loopback_frame_test(context, make_format(640, 480, 30, 1), 1500);
    loopback_frame_test(context, make_format(1280, 720, 60'000, 1001), 1500);
}

void rtp_loopback_jumbo_smoke_test(test_context& context) {
    loopback_frame_test(context, make_format(1920, 1080, 30, 1), 9000);
}

void rtp_udp_timeout_and_repeat_open_test(test_context& context) {
    for (int index = 0; index < 3; ++index) {
        udp_receiver udp_receiver;
        udp_receiver_config config;
        config.local_endpoint = {address_family::ipv4, "127.0.0.1", 0};
        config.socket.receive_wait = {
            udp_rtp::net::wait_mode::timeout, std::chrono::milliseconds{2}};
        const auto opened = udp_receiver.open(config);
        context.expect_true(opened.has_value(), "RTP UDP receiver repeatedly opens");
        if (!opened) { continue; }
        const auto format = make_format(2, 1, 30, 1);
        udp_rtp::rtp::rfc4175_receiver receiver;
        udp_rtp::rtp::rfc4175_receiver_config receiver_config;
        receiver_config.format = format;
        context.expect_true(receiver.configure(receiver_config).has_value(),
                            "timeout reassembler configures");
        copied_frame_sink sink;
        std::array<std::byte, 1500> packet_buffer{};
        const auto received = udp_rtp::rtp::receive_rfc4175_udp_packet(
            udp_receiver, packet_buffer, receiver, sink);
        context.expect_error(received.error_value(), error_code::timeout,
                             "sender disappearance reports UDP timeout");
        context.expect_true(udp_rtp::rtp::expire_rfc4175_udp_frames(receiver, sink).has_value(),
                            "timeout expiration succeeds without packets");
    }
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> rtp_integration_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"RTP RFC 4175 UDP loopback resolutions and rates", rtp_loopback_resolution_and_rate_test},
        test_case{"RTP RFC 4175 UDP jumbo 1080p smoke", rtp_loopback_jumbo_smoke_test},
        test_case{"RTP UDP timeout and repeated receiver open", rtp_udp_timeout_and_repeat_open_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
