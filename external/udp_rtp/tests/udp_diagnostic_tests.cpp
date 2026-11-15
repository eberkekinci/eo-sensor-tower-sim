#include "udp_diagnostic_tests.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"
#include "udp_rtp/net/udp_test_protocol.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::net::udp_test_header;
using udp_rtp::net::udp_test_pattern;
using udp_rtp::net::udp_test_sequence_event;
using udp_rtp::net::udp_test_sequence_tracker;
using udp_rtp::tests::test_context;

void header_vector_test(test_context& context) {
    constexpr std::array expected{
        std::byte{'U'}, std::byte{'D'}, std::byte{'P'}, std::byte{'T'},
        std::byte{1}, std::byte{1}, std::byte{0}, std::byte{0},
        std::byte{0x01}, std::byte{0x02}, std::byte{0x03}, std::byte{0x04},
        std::byte{0x05}, std::byte{0x06}, std::byte{0x07}, std::byte{0x08},
        std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04}};
    std::array<std::byte, expected.size()> encoded{};
    const auto serialized = udp_rtp::net::serialize_udp_test_header(
        {udp_test_pattern::prng, 0x0102030405060708ULL, 4}, encoded);
    context.expect_true(serialized.has_value(), "diagnostic header serializes");
    context.expect_bytes_equal(encoded, expected, "diagnostic header exact network byte vector");

    const auto parsed = udp_rtp::net::parse_udp_test_header(expected);
    context.expect_true(parsed.has_value(), "diagnostic header vector parses");
    if (parsed) {
        context.expect_equal(parsed.value().pattern, udp_test_pattern::prng, "header flags preserve pattern");
        context.expect_equal(parsed.value().sequence, std::uint64_t{0x0102030405060708ULL}, "header preserves sequence");
        context.expect_equal(parsed.value().payload_length, std::uint32_t{4}, "header preserves payload length");
    }
}

void malformed_header_test(test_context& context) {
    constexpr std::array<std::byte, 3> short_header{};
    const auto short_result = udp_rtp::net::parse_udp_test_header(short_header);
    context.expect_error(short_result.error_value(), error_code::malformed_packet, "short header is rejected");

    std::array<std::byte, udp_rtp::net::udp_test_header_bytes> header{};
    static_cast<void>(udp_rtp::net::serialize_udp_test_header(
        {udp_test_pattern::incrementing, 3, 1}, header));
    header[4] = std::byte{2};
    const auto wrong_version = udp_rtp::net::parse_udp_test_header(header);
    context.expect_error(wrong_version.error_value(), error_code::malformed_packet, "unknown version is rejected");

    static_cast<void>(udp_rtp::net::serialize_udp_test_header(
        {udp_test_pattern::incrementing, 3, 2}, header));
    const auto declared_size_mismatch = udp_rtp::net::parse_udp_test_datagram(header);
    context.expect_error(declared_size_mismatch.error_value(), error_code::malformed_packet, "declared payload mismatch is rejected");
}

void pattern_test(test_context& context) {
    std::array<std::byte, 17> incrementing{};
    udp_rtp::net::generate_udp_test_pattern(
        incrementing, udp_test_pattern::incrementing, 254, 0);
    constexpr std::array expected_incrementing{
        std::byte{254}, std::byte{255}, std::byte{0}, std::byte{1},
        std::byte{2}, std::byte{3}, std::byte{4}, std::byte{5},
        std::byte{6}, std::byte{7}, std::byte{8}, std::byte{9},
        std::byte{10}, std::byte{11}, std::byte{12}, std::byte{13}, std::byte{14}};
    context.expect_bytes_equal(incrementing, expected_incrementing, "incrementing pattern wraps deterministically");
    context.expect_true(
        udp_rtp::net::verify_udp_test_pattern(
            incrementing, udp_test_pattern::incrementing, 254, 0).has_value(),
        "incrementing pattern verifies");

    std::array<std::byte, 31> prng{};
    udp_rtp::net::generate_udp_test_pattern(prng, udp_test_pattern::prng, 12, 9988);
    context.expect_true(
        udp_rtp::net::verify_udp_test_pattern(prng, udp_test_pattern::prng, 12, 9988).has_value(),
        "seeded PRNG pattern verifies");
    const auto original = prng[9];
    prng[9] = std::byte{static_cast<unsigned char>(std::to_integer<unsigned char>(original) ^ 0x80U)};
    const auto corrupted = udp_rtp::net::verify_udp_test_pattern(prng, udp_test_pattern::prng, 12, 9988);
    context.expect_error(corrupted.error_value(), error_code::malformed_packet, "corrupted PRNG pattern is rejected");
    context.expect_equal(corrupted.error_value().detail_offset, std::size_t{9}, "corruption reports its byte offset");
}

void sequence_tracker_test(test_context& context) {
    udp_test_sequence_tracker tracker;
    context.expect_equal(tracker.account(10, 4), udp_test_sequence_event::accepted, "first sequence is accepted");
    context.expect_equal(tracker.account(12, 4), udp_test_sequence_event::accepted, "new sequence is accepted");
    context.expect_equal(tracker.account(11, 4), udp_test_sequence_event::out_of_order, "late sequence is out of order");
    context.expect_equal(tracker.account(11, 4), udp_test_sequence_event::duplicate, "repeated late sequence is duplicate");
    const auto counters = tracker.counters();
    context.expect_equal(counters.packets, std::uint64_t{4}, "tracker counts diagnostic packets");
    context.expect_equal(counters.payload_bytes, std::uint64_t{16}, "tracker counts payload bytes");
    context.expect_equal(counters.inferred_lost, std::uint64_t{1}, "tracker infers a gap");
    context.expect_equal(counters.out_of_order, std::uint64_t{1}, "tracker counts out-of-order packets");
    context.expect_equal(counters.duplicates, std::uint64_t{1}, "tracker counts duplicates");

    udp_test_sequence_tracker wrapping;
    context.expect_equal(wrapping.account(UINT64_MAX - 1U, 1), udp_test_sequence_event::accepted, "pre-wrap sequence accepted");
    context.expect_equal(wrapping.account(UINT64_MAX, 1), udp_test_sequence_event::accepted, "maximum sequence accepted");
    context.expect_equal(wrapping.account(0, 1), udp_test_sequence_event::accepted, "64-bit sequence wraps forward");
    context.expect_equal(wrapping.counters().inferred_lost, std::uint64_t{0}, "wrap does not infer loss");
}

void diagnostic_loopback_burst_test(test_context& context) {
    udp_rtp::net::udp_receiver receiver;
    udp_rtp::net::udp_receiver_config receiver_config;
    receiver_config.local_endpoint = {
        udp_rtp::net::address_family::ipv4, "127.0.0.1", 0};
    receiver_config.socket.receive_wait = {
        udp_rtp::net::wait_mode::timeout, std::chrono::milliseconds{250}};
    const auto receiver_open = receiver.open(receiver_config);
    context.expect_true(receiver_open.has_value(), "diagnostic burst receiver opens");
    if (!receiver_open) { return; }

    udp_rtp::net::udp_sender sender;
    udp_rtp::net::udp_sender_config sender_config;
    sender_config.destination = receiver.local_endpoint();
    const auto sender_open = sender.open(sender_config);
    context.expect_true(sender_open.has_value(), "diagnostic burst sender opens");
    if (!sender_open) { return; }

    std::array<std::byte, 128> packet{};
    udp_test_sequence_tracker tracker;
    for (std::uint64_t sequence = 0; sequence < 2'048; ++sequence) {
        const auto payload = std::span<std::byte>{packet}.subspan(
            udp_rtp::net::udp_test_header_bytes);
        static_cast<void>(udp_rtp::net::serialize_udp_test_header(
            {udp_test_pattern::prng, sequence, static_cast<std::uint32_t>(payload.size())},
            packet));
        udp_rtp::net::generate_udp_test_pattern(payload, udp_test_pattern::prng, sequence, 44);
        const auto sent = sender.send(packet);
        context.expect_true(static_cast<bool>(sent), "diagnostic burst datagram sends");
        const auto received = receiver.receive(packet);
        context.expect_true(static_cast<bool>(received), "diagnostic burst datagram receives");
        if (!sent || !received) { return; }
        const auto datagram = std::span<const std::byte>{packet}.first(received.bytes_received);
        const auto header = udp_rtp::net::parse_udp_test_datagram(datagram);
        context.expect_true(header.has_value(), "diagnostic burst header parses");
        if (!header) { return; }
        const auto verified = udp_rtp::net::verify_udp_test_pattern(
            datagram.subspan(udp_rtp::net::udp_test_header_bytes),
            header.value().pattern,
            header.value().sequence,
            44);
        context.expect_true(verified.has_value(), "diagnostic burst payload verifies");
        if (!verified) { return; }
        static_cast<void>(tracker.account(header.value().sequence, payload.size()));
    }
    const auto counters = tracker.counters();
    context.expect_equal(counters.packets, std::uint64_t{2'048}, "burst receives every datagram");
    context.expect_equal(counters.inferred_lost, std::uint64_t{0}, "burst has no inferred loss");
    context.expect_equal(counters.duplicates, std::uint64_t{0}, "burst has no duplicates");
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> udp_diagnostic_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"UDP diagnostic header vectors", header_vector_test},
        test_case{"UDP diagnostic malformed headers", malformed_header_test},
        test_case{"UDP diagnostic payload patterns", pattern_test},
        test_case{"UDP diagnostic sequence accounting", sequence_tracker_test},
        test_case{"UDP diagnostic loopback burst", diagnostic_loopback_burst_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
