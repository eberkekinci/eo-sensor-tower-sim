#ifndef UDP_RTP_SRC_NET_UDP_SOCKET_DETAIL_HPP
#define UDP_RTP_SRC_NET_UDP_SOCKET_DETAIL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"

namespace udp_rtp::net::detail {

using socket_handle = std::intptr_t;

constexpr socket_handle invalid_socket_handle{-1};

struct sender_target {
    std::array<std::byte, 128> address_bytes{};
    std::size_t address_size{0};
    bool connected{true};
};

[[nodiscard]] result<socket_handle> open_sender_socket(
    const udp_sender_config& config,
    sender_target& target) noexcept;

[[nodiscard]] result<socket_handle> open_receiver_socket(
    const udp_receiver_config& config,
    endpoint& local_endpoint) noexcept;

[[nodiscard]] send_result send_datagram(
    socket_handle socket,
    const sender_target& target,
    std::span<const std::byte> payload,
    wait_mode wait) noexcept;

[[nodiscard]] receive_result receive_datagram(
    socket_handle socket,
    std::span<std::byte> buffer,
    bool report_source_endpoint,
    wait_mode wait) noexcept;

void close_socket(socket_handle socket) noexcept;

} // namespace udp_rtp::net::detail

#endif
