#include "udp_rtp/net/udp_test_protocol.hpp"

#include <array>
#include <limits>

namespace udp_rtp::net {
namespace {

constexpr std::array<std::byte, 4> udp_test_magic{
    std::byte{'U'}, std::byte{'D'}, std::byte{'P'}, std::byte{'T'}};
constexpr std::byte udp_test_version{std::byte{1}};
constexpr std::size_t pattern_offset{5};
constexpr std::size_t sequence_offset{8};
constexpr std::size_t payload_length_offset{16};
constexpr std::uint64_t newer_sequence_window{std::uint64_t{1} << 63U};

void write_u32_be(
    const std::uint32_t value,
    const std::span<std::byte> destination) noexcept {
    for (std::size_t index = 0; index < 4; ++index) {
        const auto shift = static_cast<unsigned>((3U - index) * 8U);
        destination[index] = std::byte{static_cast<unsigned char>(value >> shift)};
    }
}

void write_u64_be(
    const std::uint64_t value,
    const std::span<std::byte> destination) noexcept {
    for (std::size_t index = 0; index < 8; ++index) {
        const auto shift = static_cast<unsigned>((7U - index) * 8U);
        destination[index] = std::byte{static_cast<unsigned char>(value >> shift)};
    }
}

[[nodiscard]] std::uint32_t read_u32_be(
    const std::span<const std::byte> source) noexcept {
    std::uint32_t value{0};
    for (const auto byte : source.first(4)) {
        value = static_cast<std::uint32_t>(value << 8U) |
                static_cast<std::uint32_t>(std::to_integer<unsigned char>(byte));
    }
    return value;
}

[[nodiscard]] std::uint64_t read_u64_be(
    const std::span<const std::byte> source) noexcept {
    std::uint64_t value{0};
    for (const auto byte : source.first(8)) {
        value = static_cast<std::uint64_t>(value << 8U) |
                static_cast<std::uint64_t>(std::to_integer<unsigned char>(byte));
    }
    return value;
}

[[nodiscard]] bool valid_pattern(const udp_test_pattern pattern) noexcept {
    return pattern == udp_test_pattern::incrementing ||
           pattern == udp_test_pattern::prng;
}

[[nodiscard]] std::uint64_t next_prng(std::uint64_t& state) noexcept {
    state += 0x9e3779b97f4a7c15ULL;
    auto mixed = state;
    mixed = (mixed ^ (mixed >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    mixed = (mixed ^ (mixed >> 27U)) * 0x94d049bb133111ebULL;
    return mixed ^ (mixed >> 31U);
}

[[nodiscard]] std::uint64_t initial_prng_state(
    const std::uint64_t sequence,
    const std::uint64_t seed) noexcept {
    return seed ^ (sequence * 0xd6e8feb86659fd93ULL);
}

[[nodiscard]] bool sequence_is_newer(
    const std::uint64_t candidate,
    const std::uint64_t reference) noexcept {
    const auto difference = candidate - reference;
    return difference != 0 && difference < newer_sequence_window;
}

} // namespace

result<void> serialize_udp_test_header(
    const udp_test_header& header,
    const std::span<std::byte> destination) noexcept {
    if (destination.size() < udp_test_header_bytes || !valid_pattern(header.pattern)) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }

    for (std::size_t index = 0; index < udp_test_magic.size(); ++index) {
        destination[index] = udp_test_magic[index];
    }
    destination[4] = udp_test_version;
    destination[pattern_offset] = std::byte{static_cast<unsigned char>(header.pattern)};
    destination[6] = std::byte{0};
    destination[7] = std::byte{0};
    write_u64_be(header.sequence, destination.subspan(sequence_offset, 8));
    write_u32_be(
        header.payload_length,
        destination.subspan(payload_length_offset, 4));
    return result<void>::success();
}

result<udp_test_header> parse_udp_test_header(
    const std::span<const std::byte> source) noexcept {
    if (source.size() < udp_test_header_bytes) {
        return result<udp_test_header>::failure(
            make_error(error_code::malformed_packet, 0, source.size()));
    }
    for (std::size_t index = 0; index < udp_test_magic.size(); ++index) {
        if (source[index] != udp_test_magic[index]) {
            return result<udp_test_header>::failure(
                make_error(error_code::malformed_packet, 0, index));
        }
    }
    if (source[4] != udp_test_version) {
        return result<udp_test_header>::failure(
            make_error(error_code::malformed_packet, 0, 4));
    }
    if (source[6] != std::byte{0} || source[7] != std::byte{0}) {
        return result<udp_test_header>::failure(
            make_error(error_code::malformed_packet, 0, 6));
    }

    const auto pattern = static_cast<udp_test_pattern>(
        std::to_integer<unsigned char>(source[pattern_offset]));
    if (!valid_pattern(pattern)) {
        return result<udp_test_header>::failure(
            make_error(error_code::malformed_packet, 0, pattern_offset));
    }
    return result<udp_test_header>::success(
        {pattern,
         read_u64_be(source.subspan(sequence_offset, 8)),
         read_u32_be(source.subspan(payload_length_offset, 4))});
}

result<udp_test_header> parse_udp_test_datagram(
    const std::span<const std::byte> source) noexcept {
    const auto header = parse_udp_test_header(source);
    if (!header) {
        return header;
    }
    const auto declared_payload_bytes =
        static_cast<std::size_t>(header.value().payload_length);
    if (declared_payload_bytes != source.size() - udp_test_header_bytes) {
        return result<udp_test_header>::failure(make_error(
            error_code::malformed_packet, 0, payload_length_offset));
    }
    return header;
}

void generate_udp_test_pattern(
    const std::span<std::byte> destination,
    const udp_test_pattern pattern,
    const std::uint64_t sequence,
    const std::uint64_t seed) noexcept {
    if (pattern == udp_test_pattern::incrementing) {
        for (std::size_t index = 0; index < destination.size(); ++index) {
            destination[index] = std::byte{static_cast<unsigned char>(
                static_cast<std::uint8_t>(sequence + index))};
        }
        return;
    }

    auto state = initial_prng_state(sequence, seed);
    std::uint64_t random_word{0};
    for (std::size_t index = 0; index < destination.size(); ++index) {
        if ((index % 8U) == 0U) {
            random_word = next_prng(state);
        }
        const auto shift = static_cast<unsigned>((index % 8U) * 8U);
        destination[index] = std::byte{static_cast<unsigned char>(random_word >> shift)};
    }
}

result<void> verify_udp_test_pattern(
    const std::span<const std::byte> source,
    const udp_test_pattern pattern,
    const std::uint64_t sequence,
    const std::uint64_t seed) noexcept {
    if (!valid_pattern(pattern)) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }

    auto state = initial_prng_state(sequence, seed);
    std::uint64_t random_word{0};
    for (std::size_t index = 0; index < source.size(); ++index) {
        std::byte expected{};
        if (pattern == udp_test_pattern::incrementing) {
            expected = std::byte{static_cast<unsigned char>(
                static_cast<std::uint8_t>(sequence + index))};
        } else {
            if ((index % 8U) == 0U) {
                random_word = next_prng(state);
            }
            const auto shift = static_cast<unsigned>((index % 8U) * 8U);
            expected = std::byte{static_cast<unsigned char>(random_word >> shift)};
        }
        if (source[index] != expected) {
            return result<void>::failure(
                make_error(error_code::malformed_packet, 0, index));
        }
    }
    return result<void>::success();
}

udp_test_sequence_event udp_test_sequence_tracker::account(
    const std::uint64_t sequence,
    const std::size_t payload_bytes) noexcept {
    ++counters_.packets;
    counters_.payload_bytes += static_cast<std::uint64_t>(payload_bytes);

    if (!has_highest_sequence_) {
        has_highest_sequence_ = true;
        highest_sequence_ = sequence;
        recent_sequence_bits_ = 1;
        return udp_test_sequence_event::accepted;
    }

    if (sequence_is_newer(sequence, highest_sequence_)) {
        const auto difference = sequence - highest_sequence_;
        if (difference > 1) {
            counters_.inferred_lost += difference - 1;
        }
        recent_sequence_bits_ = difference >= 64 ? 1 :
            static_cast<std::uint64_t>((recent_sequence_bits_ << difference) | 1U);
        highest_sequence_ = sequence;
        return udp_test_sequence_event::accepted;
    }

    const auto age = highest_sequence_ - sequence;
    if (age < 64) {
        const auto bit = std::uint64_t{1} << age;
        if ((recent_sequence_bits_ & bit) != 0U) {
            ++counters_.duplicates;
            return udp_test_sequence_event::duplicate;
        }
        recent_sequence_bits_ |= bit;
    }
    ++counters_.out_of_order;
    return udp_test_sequence_event::out_of_order;
}

udp_test_sequence_counters udp_test_sequence_tracker::counters() const noexcept {
    return counters_;
}

} // namespace udp_rtp::net
