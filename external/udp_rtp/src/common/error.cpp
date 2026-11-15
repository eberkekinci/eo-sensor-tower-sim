#include "udp_rtp/common/error.hpp"

namespace udp_rtp {

std::string_view error_name(const error_code code) noexcept {
    switch (code) {
    case error_code::none:
        return "none";
    case error_code::invalid_argument:
        return "invalid_argument";
    case error_code::invalid_endpoint:
        return "invalid_endpoint";
    case error_code::unsupported_address_family:
        return "unsupported_address_family";
    case error_code::unsupported_configuration:
        return "unsupported_configuration";
    case error_code::arithmetic_overflow:
        return "arithmetic_overflow";
    case error_code::not_open:
        return "not_open";
    case error_code::already_open:
        return "already_open";
    case error_code::would_block:
        return "would_block";
    case error_code::timeout:
        return "timeout";
    case error_code::closed:
        return "closed";
    case error_code::truncated:
        return "truncated";
    case error_code::datagram_too_large:
        return "datagram_too_large";
    case error_code::buffer_too_small:
        return "buffer_too_small";
    case error_code::malformed_packet:
        return "malformed_packet";
    case error_code::unexpected_payload_type:
        return "unexpected_payload_type";
    case error_code::unexpected_ssrc:
        return "unexpected_ssrc";
    case error_code::unsupported_feature:
        return "unsupported_feature";
    case error_code::not_implemented:
        return "not_implemented";
    case error_code::platform_error:
        return "platform_error";
    }
    return "unknown";
}

} // namespace udp_rtp
