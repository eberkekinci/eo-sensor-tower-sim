#include "udp_tests.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <future>
#include <span>
#include <thread>
#include <vector>

#include "udp_rtp/net/packet_size.hpp"
#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::net::address_family;
using udp_rtp::net::endpoint;
using udp_rtp::net::fragmentation_policy;
using udp_rtp::net::udp_receiver;
using udp_rtp::net::udp_receiver_config;
using udp_rtp::net::udp_sender;
using udp_rtp::net::udp_sender_config;
using udp_rtp::tests::test_context;

[[nodiscard]] udp_receiver_config loopback_receiver_config(
    const std::chrono::milliseconds timeout = std::chrono::milliseconds{250}) {
    udp_receiver_config config;
    config.local_endpoint = {address_family::ipv4, "127.0.0.1", 0};
    config.socket.receive_wait = {udp_rtp::net::wait_mode::timeout, timeout};
    config.report_source_endpoint = true;
    return config;
}

[[nodiscard]] udp_sender_config loopback_sender_config(
    const endpoint& destination,
    const bool connect_to_destination = true) {
    udp_sender_config config;
    config.destination = destination;
    config.connect_to_destination = connect_to_destination;
    return config;
}

void udp_configuration_test(test_context& context) {
    udp_sender sender;
    udp_sender_config invalid_destination;
    invalid_destination.destination = {address_family::ipv4, "not-an-ip", 5000};
    const auto invalid_destination_result = sender.open(invalid_destination);
    context.expect_error(invalid_destination_result.error_value(),
                         error_code::invalid_endpoint,
                         "sender rejects an invalid IPv4 destination");

    udp_receiver receiver;
    auto invalid_timeout = loopback_receiver_config();
    invalid_timeout.socket.receive_wait.timeout = std::chrono::milliseconds{0};
    const auto invalid_timeout_result = receiver.open(invalid_timeout);
    context.expect_error(invalid_timeout_result.error_value(),
                         error_code::invalid_argument,
                         "timeout mode requires a positive timeout");

    auto invalid_mtu = loopback_receiver_config();
    invalid_mtu.socket.path_mtu_bytes = 28;
    const auto invalid_mtu_result = receiver.open(invalid_mtu);
    context.expect_error(invalid_mtu_result.error_value(),
                         error_code::unsupported_configuration,
                         "an MTU with no UDP payload is rejected");

    auto ipv6 = loopback_receiver_config();
    ipv6.local_endpoint.family = address_family::ipv6;
    const auto ipv6_result = receiver.open(ipv6);
    context.expect_error(ipv6_result.error_value(),
                         error_code::unsupported_address_family,
                         "the IPv4-only transport rejects IPv6 explicitly");
}

void udp_mtu_policy_test(test_context& context) {
    const udp_rtp::net::udp_packet_size_request jumbo{
        address_family::ipv4,
        9000,
        fragmentation_policy::avoid_ip_fragmentation};
    const auto jumbo_limits = udp_rtp::net::calculate_udp_packet_size_limits(jumbo);
    context.expect_true(jumbo_limits.has_value(), "jumbo MTU sizing succeeds");
    context.expect_equal(jumbo_limits.value().max_udp_payload_bytes,
                         std::size_t{8972},
                         "jumbo UDP payload excludes IPv4 and UDP headers");

    auto fragmentable = jumbo;
    fragmentable.fragmentation = fragmentation_policy::allow_ip_fragmentation;
    const auto fragmentable_limits =
        udp_rtp::net::calculate_udp_packet_size_limits(fragmentable);
    context.expect_true(fragmentable_limits.has_value(),
                        "fragmentation opt-in sizing succeeds");
    context.expect_equal(fragmentable_limits.value().max_udp_payload_bytes,
                         std::size_t{65507},
                         "fragmentation opt-in permits the IPv4 UDP protocol limit");
    context.expect_true(fragmentable_limits.value().may_require_ip_fragmentation,
                        "fragmentation opt-in is reported to callers");
}

void udp_loopback_binary_test(test_context& context) {
    udp_receiver receiver;
    const auto receiver_open = receiver.open(loopback_receiver_config());
    context.expect_true(receiver_open.has_value(), "loopback receiver opens");
    if (!receiver_open) {
        return;
    }

    const auto local = receiver.local_endpoint();
    context.expect_true(local.port != 0, "ephemeral receiver port is reported");
    udp_sender sender;
    const auto sender_open = sender.open(loopback_sender_config(local, false));
    context.expect_true(sender_open.has_value(), "unconnected loopback sender opens");
    if (!sender_open) {
        return;
    }

    constexpr std::array payload{
        std::byte{0x00}, std::byte{0xff}, std::byte{0x01},
        std::byte{0x00}, std::byte{0x7e}, std::byte{0x55}, std::byte{0xa1}};
    const auto sent = sender.send(std::span<const std::byte>{payload});
    context.expect_true(static_cast<bool>(sent), "binary datagram sends");
    context.expect_equal(sent.bytes_sent, payload.size(), "send reports exact bytes");

    std::array<std::byte, 32> received_buffer{};
    const auto received = receiver.receive(std::span<std::byte>{received_buffer});
    context.expect_true(static_cast<bool>(received), "binary datagram receives");
    context.expect_equal(received.bytes_received,
                         payload.size(),
                         "receive reports exact binary length");
    context.expect_bytes_equal(
        std::span<const std::byte>{received_buffer}.first(payload.size()),
        std::span<const std::byte>{payload},
        "embedded zero and odd-size bytes survive loopback");
    context.expect_equal(received.source.address,
                         std::string{"127.0.0.1"},
                         "source address is reported on request");
    context.expect_true(received.source.port != 0, "source port is reported");

    const auto sender_counts = sender.counters();
    const auto receiver_counts = receiver.counters();
    context.expect_equal(sender_counts.packets, std::uint64_t{1}, "send packet counter increments");
    context.expect_equal(sender_counts.bytes,
                         static_cast<std::uint64_t>(payload.size()),
                         "send byte counter increments");
    context.expect_equal(receiver_counts.packets,
                         std::uint64_t{1},
                         "receive packet counter increments");
}

void udp_boundary_and_truncation_test(test_context& context) {
    udp_receiver receiver;
    const auto receiver_open = receiver.open(loopback_receiver_config());
    context.expect_true(receiver_open.has_value(), "boundary receiver opens");
    if (!receiver_open) {
        return;
    }

    udp_sender sender;
    const auto sender_open = sender.open(loopback_sender_config(receiver.local_endpoint()));
    context.expect_true(sender_open.has_value(), "boundary sender opens");
    if (!sender_open) {
        return;
    }

    std::vector<std::byte> boundary(1472, std::byte{0x3c});
    const auto boundary_send = sender.send(boundary);
    context.expect_true(static_cast<bool>(boundary_send),
                        "standard-MTU payload boundary sends");
    std::vector<std::byte> boundary_receive(boundary.size());
    const auto boundary_result = receiver.receive(boundary_receive);
    context.expect_true(static_cast<bool>(boundary_result),
                        "standard-MTU payload boundary receives");
    context.expect_bytes_equal(boundary_receive,
                               boundary,
                               "standard-MTU boundary bytes are unchanged");

    std::vector<std::byte> oversized(1473, std::byte{0x21});
    const auto oversized_result = sender.send(oversized);
    context.expect_error(oversized_result.error_value,
                         error_code::datagram_too_large,
                         "default fragmentation policy rejects oversize datagrams");

    udp_sender fragmenting_sender;
    auto fragmenting_config = loopback_sender_config(receiver.local_endpoint());
    fragmenting_config.socket.fragmentation =
        fragmentation_policy::allow_ip_fragmentation;
    const auto fragmenting_open = fragmenting_sender.open(fragmenting_config);
    context.expect_true(fragmenting_open.has_value(),
                        "fragmentation-opt-in sender opens");
    if (fragmenting_open) {
        const auto fragmented_send = fragmenting_sender.send(oversized);
        context.expect_true(static_cast<bool>(fragmented_send),
                            "fragmentation opt-in submits an oversized datagram");
        std::vector<std::byte> fragmented_receive(oversized.size());
        const auto fragmented_result = receiver.receive(fragmented_receive);
        context.expect_true(static_cast<bool>(fragmented_result),
                            "local loopback accepts the fragmentation-opt-in datagram");
        context.expect_bytes_equal(fragmented_receive,
                                   oversized,
                                   "fragmentation-opt-in bytes are unchanged on loopback");
    }

    constexpr std::array truncation_payload{
        std::byte{0x10}, std::byte{0x20}, std::byte{0x30},
        std::byte{0x40}, std::byte{0x50}, std::byte{0x60}};
    const auto truncation_send = sender.send(truncation_payload);
    context.expect_true(static_cast<bool>(truncation_send), "truncation test datagram sends");
    std::array<std::byte, 3> short_buffer{};
    const auto truncation = receiver.receive(short_buffer);
    context.expect_error(truncation.error_value,
                         error_code::truncated,
                         "short receive buffer reports truncation");
    context.expect_equal(truncation.bytes_received,
                         short_buffer.size(),
                         "truncation reports copied bytes");
    context.expect_true(truncation.datagram_bytes >= truncation.bytes_received,
                        "truncation reports a non-underflowing datagram length");
}

void udp_zero_timeout_and_reopen_test(test_context& context) {
    udp_receiver receiver;
    const auto receiver_open = receiver.open(loopback_receiver_config());
    context.expect_true(receiver_open.has_value(), "zero-byte receiver opens");
    if (!receiver_open) {
        return;
    }
    udp_sender sender;
    const auto sender_open = sender.open(loopback_sender_config(receiver.local_endpoint()));
    context.expect_true(sender_open.has_value(), "zero-byte sender opens");
    if (!sender_open) {
        return;
    }

    const std::span<const std::byte> empty_payload;
    const auto zero_send = sender.send(empty_payload);
    context.expect_true(static_cast<bool>(zero_send), "zero-byte UDP payload sends");
    std::array<std::byte, 1> buffer{};
    const auto zero_receive = receiver.receive(buffer);
    context.expect_true(static_cast<bool>(zero_receive), "zero-byte UDP payload receives");
    context.expect_equal(zero_receive.bytes_received,
                         std::size_t{0},
                         "zero-byte receive is explicit");

    const auto timeout = receiver.receive(buffer);
    context.expect_error(timeout.error_value,
                         error_code::timeout,
                         "configured receive timeout is reported");

    sender.close();
    receiver.close();
    for (int index = 0; index < 3; ++index) {
        const auto reopen = receiver.open(loopback_receiver_config());
        context.expect_true(reopen.has_value(), "receiver supports repeated open and close");
        receiver.close();
    }
}

void udp_receiver_close_test(test_context& context) {
    udp_receiver receiver;
    auto config = loopback_receiver_config();
    config.socket.receive_wait = {
        udp_rtp::net::wait_mode::blocking, std::chrono::milliseconds{0}};
    const auto opened = receiver.open(config);
    context.expect_true(opened.has_value(), "blocking receiver opens");
    if (!opened) {
        return;
    }

    std::promise<void> entered_promise;
    auto entered = entered_promise.get_future();
    std::promise<udp_rtp::net::receive_result> result_promise;
    auto result = result_promise.get_future();
    std::thread waiting_receiver([&receiver,
                                  &entered_promise,
                                  &result_promise]() {
        std::array<std::byte, 8> buffer{};
        entered_promise.set_value();
        result_promise.set_value(receiver.receive(buffer));
    });
    entered.wait();
    receiver.close();
    waiting_receiver.join();

    const auto closed = result.get();
    context.expect_error(closed.error_value,
                         error_code::closed,
                         "close unblocks a blocking receiver with closed status");
}

void udp_receiver_shutdown_stress_test(test_context& context) {
    constexpr std::size_t iterations = 32;
    for (std::size_t iteration = 0; iteration < iterations; ++iteration) {
        udp_receiver receiver;
        auto config = loopback_receiver_config();
        config.socket.receive_wait = {
            udp_rtp::net::wait_mode::blocking, std::chrono::milliseconds{0}};
        const auto opened = receiver.open(config);
        context.expect_true(
            opened.has_value(), "shutdown-stress receiver opens");
        if (!opened) {
            continue;
        }

        std::promise<void> entered_promise;
        auto entered = entered_promise.get_future();
        std::promise<udp_rtp::net::receive_result> result_promise;
        auto result = result_promise.get_future();
        std::thread waiting_receiver([
            &receiver, &entered_promise, &result_promise]() {
            std::array<std::byte, 8> buffer{};
            entered_promise.set_value();
            result_promise.set_value(receiver.receive(buffer));
        });
        entered.wait();
        receiver.close();
        waiting_receiver.join();

        context.expect_error(
            result.get().error_value,
            error_code::closed,
            "each shutdown-stress receive returns closed");
    }
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> udp_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"UDP configuration validation", udp_configuration_test},
        test_case{"UDP MTU and fragmentation policy", udp_mtu_policy_test},
        test_case{"UDP arbitrary binary loopback", udp_loopback_binary_test},
        test_case{"UDP boundary and truncation", udp_boundary_and_truncation_test},
        test_case{"UDP zero-byte timeout and reopen", udp_zero_timeout_and_reopen_test},
        test_case{"UDP close unblocks receive", udp_receiver_close_test},
        test_case{"UDP shutdown stress", udp_receiver_shutdown_stress_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
