#ifndef UDP_RTP_RTP_RFC4175_UDP_HPP
#define UDP_RTP_RTP_RFC4175_UDP_HPP

#include <cstddef>
#include <span>

#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"

namespace udp_rtp::rtp {

// A packetizer sink that maps one RTP packet directly to one UDP datagram.
// The sender owns its socket and applies its configured MTU policy.
class rfc4175_udp_sender_sink final : public packet_sink {
public:
    explicit rfc4175_udp_sender_sink(net::udp_sender& sender) noexcept;

    [[nodiscard]] result<void> emit(
        std::span<const std::byte> packet) noexcept override;

private:
    net::udp_sender& sender_;
};

// Receives one RTP-over-UDP datagram into caller-provided storage, then feeds
// it to the socket-independent RFC 4175 reassembler.
[[nodiscard]] result<packet_disposition> receive_rfc4175_udp_packet(
    net::udp_receiver& udp_receiver,
    std::span<std::byte> packet_buffer,
    rfc4175_receiver& receiver,
    frame_sink& sink) noexcept;

[[nodiscard]] result<void> expire_rfc4175_udp_frames(
    rfc4175_receiver& receiver,
    frame_sink& sink) noexcept;

} // namespace udp_rtp::rtp

#endif
