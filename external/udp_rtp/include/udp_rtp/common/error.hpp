#ifndef UDP_RTP_COMMON_ERROR_HPP
#define UDP_RTP_COMMON_ERROR_HPP

#include <cstddef>
#include <string_view>

namespace udp_rtp {

enum class error_code {
    none,
    invalid_argument,
    invalid_endpoint,
    unsupported_address_family,
    unsupported_configuration,
    arithmetic_overflow,
    not_open,
    already_open,
    would_block,
    timeout,
    closed,
    truncated,
    datagram_too_large,
    buffer_too_small,
    malformed_packet,
    unexpected_payload_type,
    unexpected_ssrc,
    unsupported_feature,
    not_implemented,
    platform_error
};

struct error {
    error_code code{error_code::none};
    int platform_code{0};
    std::size_t detail_offset{0};

    [[nodiscard]] constexpr bool succeeded() const noexcept {
        return code == error_code::none;
    }

    [[nodiscard]] constexpr explicit operator bool() const noexcept {
        return !succeeded();
    }
};

[[nodiscard]] constexpr error make_error(
    error_code code,
    int platform_code = 0,
    std::size_t detail_offset = 0) noexcept {
    return error{code, platform_code, detail_offset};
}

[[nodiscard]] std::string_view error_name(error_code code) noexcept;

} // namespace udp_rtp

#endif
