#include "udp_rtp/net/packet_size.hpp"

#include <algorithm>
#include <limits>

namespace udp_rtp::net {
namespace {

constexpr std::size_t ipv4_header_bytes = 20;
constexpr std::size_t ipv6_header_bytes = 40;
constexpr std::size_t udp_header_bytes = 8;
constexpr std::size_t ipv4_max_ip_packet_bytes = 65'535;
constexpr std::size_t ipv6_max_ip_packet_bytes =
    ipv6_header_bytes + std::numeric_limits<std::uint16_t>::max();

struct family_limits {
    std::size_t ip_header_bytes;
    std::size_t max_ip_packet_bytes;
};

result<family_limits> limits_for_family(const address_family family) noexcept {
    switch (family) {
    case address_family::ipv4:
        return result<family_limits>::success(
            {ipv4_header_bytes, ipv4_max_ip_packet_bytes});
    case address_family::ipv6:
        return result<family_limits>::success(
            {ipv6_header_bytes, ipv6_max_ip_packet_bytes});
    }
    return result<family_limits>::failure(
        make_error(error_code::unsupported_address_family));
}

bool multiply_would_overflow(
    const std::size_t left,
    const std::size_t right) noexcept {
    return right != 0 && left > std::numeric_limits<std::size_t>::max() / right;
}

bool add_would_overflow(
    const std::size_t left,
    const std::size_t right) noexcept {
    return left > std::numeric_limits<std::size_t>::max() - right;
}

} // namespace

result<udp_packet_size_limits> calculate_udp_packet_size_limits(
    const udp_packet_size_request& request) noexcept {
    const auto family_result = limits_for_family(request.family);
    if (!family_result) {
        return result<udp_packet_size_limits>::failure(
            family_result.error_value());
    }

    const auto family = family_result.value();
    const auto required_headers = family.ip_header_bytes + udp_header_bytes;
    if (request.path_mtu_bytes <= required_headers) {
        return result<udp_packet_size_limits>::failure(
            make_error(error_code::unsupported_configuration));
    }

    std::size_t max_ip_packet_bytes = 0;
    bool may_require_ip_fragmentation = false;
    if (request.fragmentation == fragmentation_policy::avoid_ip_fragmentation) {
        max_ip_packet_bytes =
            std::min(request.path_mtu_bytes, family.max_ip_packet_bytes);
    } else {
        max_ip_packet_bytes = family.max_ip_packet_bytes;
        may_require_ip_fragmentation =
            max_ip_packet_bytes > request.path_mtu_bytes;
    }

    const auto max_udp_datagram_bytes =
        max_ip_packet_bytes - family.ip_header_bytes;
    const auto max_udp_payload_bytes =
        max_udp_datagram_bytes - udp_header_bytes;

    return result<udp_packet_size_limits>::success(
        {request.path_mtu_bytes,
         family.ip_header_bytes,
         udp_header_bytes,
         max_ip_packet_bytes,
         max_udp_datagram_bytes,
         max_udp_payload_bytes,
         may_require_ip_fragmentation});
}

result<rfc4175_packet_size_limits> calculate_rfc4175_packet_size_limits(
    const rfc4175_packet_size_request& request) noexcept {
    if (request.rtp_header_bytes == 0 ||
        request.extended_sequence_bytes == 0 ||
        request.scan_line_header_count == 0 ||
        request.scan_line_header_bytes == 0 ||
        request.pgroup_bytes == 0) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::invalid_argument));
    }

    if (multiply_would_overflow(
            request.scan_line_header_count,
            request.scan_line_header_bytes)) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::arithmetic_overflow));
    }
    const auto line_headers_bytes =
        request.scan_line_header_count * request.scan_line_header_bytes;

    if (add_would_overflow(
            request.extended_sequence_bytes,
            line_headers_bytes)) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::arithmetic_overflow));
    }
    const auto payload_header_bytes =
        request.extended_sequence_bytes + line_headers_bytes;

    if (add_would_overflow(request.rtp_header_bytes, payload_header_bytes)) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::arithmetic_overflow));
    }
    const auto non_video_bytes =
        request.rtp_header_bytes + payload_header_bytes;

    const auto udp_result = calculate_udp_packet_size_limits(request.udp);
    if (!udp_result) {
        return result<rfc4175_packet_size_limits>::failure(
            udp_result.error_value());
    }
    const auto udp = udp_result.value();
    if (non_video_bytes >= udp.max_udp_payload_bytes) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::datagram_too_large));
    }

    const auto unaligned_video_bytes =
        udp.max_udp_payload_bytes - non_video_bytes;
    const auto video_bytes =
        unaligned_video_bytes - (unaligned_video_bytes % request.pgroup_bytes);
    if (video_bytes == 0) {
        return result<rfc4175_packet_size_limits>::failure(
            make_error(error_code::datagram_too_large));
    }

    return result<rfc4175_packet_size_limits>::success(
        {udp,
         udp.max_udp_payload_bytes,
         request.rtp_header_bytes,
         payload_header_bytes,
         video_bytes});
}

} // namespace udp_rtp::net
