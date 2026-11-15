#ifndef UDP_RTP_NET_ENDPOINT_HPP
#define UDP_RTP_NET_ENDPOINT_HPP

#include <cstdint>
#include <string>

namespace udp_rtp::net {

enum class address_family {
    ipv4,
    ipv6
};

struct endpoint {
    address_family family{address_family::ipv4};
    std::string address;
    std::uint16_t port{0};
};

} // namespace udp_rtp::net

#endif
