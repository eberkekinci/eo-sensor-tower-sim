#ifndef UDP_RTP_APPS_RTP4175_CLI_SUPPORT_HPP
#define UDP_RTP_APPS_RTP4175_CLI_SUPPORT_HPP

#include <cstdint>
#include <limits>
#include <string_view>

#include "udp_cli_support.hpp"

#include "udp_rtp/video/video_stream_format.hpp"

namespace udp_rtp::apps {

inline bool parse_u32(const std::string_view text, std::uint32_t& value) noexcept {
    std::uint64_t parsed{0};
    if (!parse_u64(text, parsed) || parsed > std::numeric_limits<std::uint32_t>::max()) {
        return false;
    }
    value = static_cast<std::uint32_t>(parsed);
    return true;
}

inline bool parse_payload_type(
    const std::string_view text, std::uint8_t& value) noexcept {
    std::uint64_t parsed{0};
    if (!parse_u64(text, parsed) || parsed > 127U) {
        return false;
    }
    value = static_cast<std::uint8_t>(parsed);
    return true;
}

inline bool parse_rate(
    const std::string_view text, udp_rtp::video::rational_rate& value) noexcept {
    const auto slash = text.find('/');
    std::uint32_t numerator{0};
    std::uint32_t denominator{1};
    if (slash == std::string_view::npos) {
        if (!parse_u32(text, numerator)) {
            return false;
        }
    } else if (!parse_u32(text.substr(0, slash), numerator) ||
               !parse_u32(text.substr(slash + 1U), denominator)) {
        return false;
    }
    if (numerator == 0 || denominator == 0) {
        return false;
    }
    value = {numerator, denominator};
    return true;
}

} // namespace udp_rtp::apps

#endif
