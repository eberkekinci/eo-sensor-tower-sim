#ifndef UDP_RTP_NET_PACKET_SIZE_HPP
#define UDP_RTP_NET_PACKET_SIZE_HPP

#include <cstddef>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/endpoint.hpp"

namespace udp_rtp::net {

enum class fragmentation_policy {
    avoid_ip_fragmentation,
    allow_ip_fragmentation
};

struct udp_packet_size_request {
    address_family family{address_family::ipv4};
    std::size_t path_mtu_bytes{1500};
    fragmentation_policy fragmentation{
        fragmentation_policy::avoid_ip_fragmentation};
};

struct udp_packet_size_limits {
    std::size_t configured_path_mtu_bytes{0};
    std::size_t ip_header_bytes{0};
    std::size_t udp_header_bytes{0};
    std::size_t max_ip_packet_bytes{0};
    std::size_t max_udp_datagram_bytes{0};
    std::size_t max_udp_payload_bytes{0};
    bool may_require_ip_fragmentation{false};
};

struct rfc4175_packet_size_request {
    udp_packet_size_request udp;
    std::size_t rtp_header_bytes{12};
    std::size_t extended_sequence_bytes{2};
    std::size_t scan_line_header_count{1};
    std::size_t scan_line_header_bytes{6};
    std::size_t pgroup_bytes{4};
};

struct rfc4175_packet_size_limits {
    udp_packet_size_limits udp;
    std::size_t max_rtp_packet_bytes{0};
    std::size_t rtp_header_bytes{0};
    std::size_t rfc4175_payload_header_bytes{0};
    std::size_t max_video_data_bytes{0};
};

[[nodiscard]] result<udp_packet_size_limits> calculate_udp_packet_size_limits(
    const udp_packet_size_request& request) noexcept;

[[nodiscard]] result<rfc4175_packet_size_limits>
calculate_rfc4175_packet_size_limits(
    const rfc4175_packet_size_request& request) noexcept;

} // namespace udp_rtp::net

#endif
