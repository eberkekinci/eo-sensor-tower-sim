#ifndef UDP_RTP_NET_UDP_TEST_PROTOCOL_HPP
#define UDP_RTP_NET_UDP_TEST_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <span>

#include "udp_rtp/common/result.hpp"

namespace udp_rtp::net {

// This small protocol is for the udp_sender and udp_receiver diagnostics only.
// The generic UDP transport neither adds nor requires this header.
constexpr std::size_t udp_test_header_bytes{20};

enum class udp_test_pattern : std::uint8_t {
    incrementing = 0,
    prng = 1
};

struct udp_test_header {
    udp_test_pattern pattern{udp_test_pattern::incrementing};
    std::uint64_t sequence{0};
    std::uint32_t payload_length{0};
};

[[nodiscard]] result<void> serialize_udp_test_header(
    const udp_test_header& header,
    std::span<std::byte> destination) noexcept;

[[nodiscard]] result<udp_test_header> parse_udp_test_header(
    std::span<const std::byte> source) noexcept;

// Validates the header and that the enclosing datagram has exactly the declared
// payload size. The returned header describes source after its fixed header.
[[nodiscard]] result<udp_test_header> parse_udp_test_datagram(
    std::span<const std::byte> source) noexcept;

void generate_udp_test_pattern(
    std::span<std::byte> destination,
    udp_test_pattern pattern,
    std::uint64_t sequence,
    std::uint64_t seed) noexcept;

// A malformed_packet error identifies the first mismatching payload byte.
[[nodiscard]] result<void> verify_udp_test_pattern(
    std::span<const std::byte> source,
    udp_test_pattern pattern,
    std::uint64_t sequence,
    std::uint64_t seed) noexcept;

enum class udp_test_sequence_event {
    accepted,
    duplicate,
    out_of_order
};

struct udp_test_sequence_counters {
    std::uint64_t packets{0};
    std::uint64_t payload_bytes{0};
    std::uint64_t duplicates{0};
    std::uint64_t out_of_order{0};
    std::uint64_t inferred_lost{0};
};

class udp_test_sequence_tracker {
public:
    [[nodiscard]] udp_test_sequence_event account(
        std::uint64_t sequence,
        std::size_t payload_bytes) noexcept;

    [[nodiscard]] udp_test_sequence_counters counters() const noexcept;

private:
    bool has_highest_sequence_{false};
    std::uint64_t highest_sequence_{0};
    std::uint64_t recent_sequence_bits_{0};
    udp_test_sequence_counters counters_{};
};

} // namespace udp_rtp::net

#endif
