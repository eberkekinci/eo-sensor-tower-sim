#include "udp_rtp/rtp/rfc4175_udp.hpp"

namespace udp_rtp::rtp {

rfc4175_udp_sender_sink::rfc4175_udp_sender_sink(
    net::udp_sender& sender) noexcept
    : sender_(sender) {}

result<void> rfc4175_udp_sender_sink::emit(
    const std::span<const std::byte> packet) noexcept {
    const auto sent = sender_.send(packet);
    if (!sent) {
        return result<void>::failure(sent.error_value);
    }
    if (sent.bytes_sent != packet.size()) {
        return result<void>::failure(make_error(error_code::platform_error));
    }
    return result<void>::success();
}

result<packet_disposition> receive_rfc4175_udp_packet(
    net::udp_receiver& udp_receiver,
    const std::span<std::byte> packet_buffer,
    rfc4175_receiver& receiver,
    frame_sink& sink) noexcept {
    const auto received = udp_receiver.receive(packet_buffer);
    if (!received) {
        return result<packet_disposition>::failure(received.error_value);
    }
    return receiver.receive_packet(
        packet_buffer.first(received.bytes_received),
        rfc4175_receiver::clock::now(), sink);
}

result<void> expire_rfc4175_udp_frames(
    rfc4175_receiver& receiver,
    frame_sink& sink) noexcept {
    return receiver.expire_frames(rfc4175_receiver::clock::now(), sink);
}

} // namespace udp_rtp::rtp
