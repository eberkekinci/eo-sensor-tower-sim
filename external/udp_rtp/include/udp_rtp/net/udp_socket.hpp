#ifndef UDP_RTP_NET_UDP_SOCKET_HPP
#define UDP_RTP_NET_UDP_SOCKET_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>

#include "udp_rtp/common/error.hpp"
#include "udp_rtp/net/endpoint.hpp"
#include "udp_rtp/net/packet_size.hpp"

namespace udp_rtp::net {

enum class wait_mode {
    blocking,
    non_blocking,
    timeout
};

struct io_wait_policy {
    wait_mode mode{wait_mode::blocking};
    std::chrono::milliseconds timeout{0};
};

struct udp_socket_options {
    std::size_t receive_buffer_bytes{0};
    std::size_t send_buffer_bytes{0};
    std::size_t path_mtu_bytes{1500};
    fragmentation_policy fragmentation{
        fragmentation_policy::avoid_ip_fragmentation};
    io_wait_policy receive_wait;
    io_wait_policy send_wait;
};

struct socket_counters {
    std::uint64_t packets{0};
    std::uint64_t bytes{0};
    std::uint64_t errors{0};
};

struct send_result {
    error error_value;
    std::size_t bytes_sent{0};

    [[nodiscard]] explicit operator bool() const noexcept {
        return error_value.succeeded();
    }
};

struct receive_result {
    error error_value;
    std::size_t bytes_received{0};
    // For a truncated datagram this is the full length when the platform makes
    // it available; otherwise it is the copied length.
    std::size_t datagram_bytes{0};
    endpoint source;

    [[nodiscard]] explicit operator bool() const noexcept {
        return error_value.succeeded();
    }
};

} // namespace udp_rtp::net

#endif
