#ifndef UDP_RTP_NET_UDP_RECEIVER_HPP
#define UDP_RTP_NET_UDP_RECEIVER_HPP

#include <cstddef>
#include <memory>
#include <span>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/udp_socket.hpp"

namespace udp_rtp::net {

struct udp_receiver_config {
    endpoint local_endpoint;
    udp_socket_options socket;
    // Source address formatting is opt-in because endpoint::address owns text.
    // Leaving this disabled keeps ordinary receive calls allocation-free.
    bool report_source_endpoint{false};
};

class udp_receiver {
public:
    udp_receiver() noexcept;
    ~udp_receiver();

    udp_receiver(udp_receiver&& other) noexcept;
    udp_receiver& operator=(udp_receiver&& other) noexcept;

    udp_receiver(const udp_receiver&) = delete;
    udp_receiver& operator=(const udp_receiver&) = delete;

    [[nodiscard]] result<void> open(const udp_receiver_config& config) noexcept;
    [[nodiscard]] receive_result receive(std::span<std::byte> buffer) noexcept;
    void close() noexcept;

    [[nodiscard]] bool is_open() const noexcept;
    [[nodiscard]] socket_counters counters() const noexcept;
    [[nodiscard]] endpoint local_endpoint() const;

private:
    class implementation;
    std::unique_ptr<implementation> implementation_;
};

} // namespace udp_rtp::net

#endif
