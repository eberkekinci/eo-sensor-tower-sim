#ifndef UDP_RTP_NET_UDP_SENDER_HPP
#define UDP_RTP_NET_UDP_SENDER_HPP

#include <cstddef>
#include <memory>
#include <optional>
#include <span>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/net/udp_socket.hpp"

namespace udp_rtp::net {

struct udp_sender_config {
    std::optional<endpoint> local_endpoint;
    endpoint destination;
    udp_socket_options socket;
    bool connect_to_destination{true};
};

class udp_sender {
public:
    udp_sender() noexcept;
    ~udp_sender();

    udp_sender(udp_sender&& other) noexcept;
    udp_sender& operator=(udp_sender&& other) noexcept;

    udp_sender(const udp_sender&) = delete;
    udp_sender& operator=(const udp_sender&) = delete;

    [[nodiscard]] result<void> open(const udp_sender_config& config) noexcept;
    [[nodiscard]] send_result send(std::span<const std::byte> payload) noexcept;
    void close() noexcept;

    [[nodiscard]] bool is_open() const noexcept;
    [[nodiscard]] socket_counters counters() const noexcept;

private:
    class implementation;
    std::unique_ptr<implementation> implementation_;
};

} // namespace udp_rtp::net

#endif
