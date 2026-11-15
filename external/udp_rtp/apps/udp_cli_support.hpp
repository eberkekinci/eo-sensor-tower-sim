#ifndef UDP_RTP_APPS_UDP_CLI_SUPPORT_HPP
#define UDP_RTP_APPS_UDP_CLI_SUPPORT_HPP

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string_view>

#include "udp_rtp/net/udp_test_protocol.hpp"

namespace udp_rtp::apps {

inline bool parse_u64(const std::string_view text, std::uint64_t& value) noexcept {
    if (text.empty()) {
        return false;
    }
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value, 10);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
}

inline bool parse_size(const std::string_view text, std::size_t& value) noexcept {
    std::uint64_t parsed{0};
    if (!parse_u64(text, parsed) ||
        parsed > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        return false;
    }
    value = static_cast<std::size_t>(parsed);
    return true;
}

inline bool parse_port(
    const std::string_view text,
    std::uint16_t& value,
    const bool allow_zero = false) noexcept {
    std::uint64_t parsed{0};
    if (!parse_u64(text, parsed) || parsed > 65'535 ||
        (!allow_zero && parsed == 0)) {
        return false;
    }
    value = static_cast<std::uint16_t>(parsed);
    return true;
}

inline bool parse_pattern(
    const std::string_view text,
    udp_rtp::net::udp_test_pattern& value) noexcept {
    if (text == "incrementing") {
        value = udp_rtp::net::udp_test_pattern::incrementing;
        return true;
    }
    if (text == "prng") {
        value = udp_rtp::net::udp_test_pattern::prng;
        return true;
    }
    return false;
}

inline void print_option_error(
    const std::string_view option,
    const std::string_view detail) {
    std::cerr << "invalid " << option << ": " << detail << '\n';
}

} // namespace udp_rtp::apps

#endif
