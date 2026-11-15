#include "udp_socket_detail.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <limits>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace udp_rtp::net::detail {
namespace {

[[nodiscard]] int native_socket(const socket_handle socket) noexcept {
    return static_cast<int>(socket);
}

[[nodiscard]] error socket_error(const int error_number, const wait_mode wait) noexcept {
    if (error_number == EAGAIN || error_number == EWOULDBLOCK) {
        return make_error(wait == wait_mode::timeout ? error_code::timeout
                                                     : error_code::would_block,
                          error_number);
    }
    return make_error(error_code::platform_error, error_number);
}

[[nodiscard]] result<sockaddr_in> make_ipv4_address(
    const endpoint& value,
    const bool require_port) noexcept {
    if (value.family != address_family::ipv4) {
        return result<sockaddr_in>::failure(
            make_error(error_code::unsupported_address_family));
    }
    if (value.address.empty() || (require_port && value.port == 0)) {
        return result<sockaddr_in>::failure(make_error(error_code::invalid_endpoint));
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(value.port);
    if (inet_pton(AF_INET, value.address.c_str(), &address.sin_addr) != 1) {
        return result<sockaddr_in>::failure(make_error(error_code::invalid_endpoint));
    }
    return result<sockaddr_in>::success(address);
}

[[nodiscard]] error configure_timeout(
    const int socket,
    const int option,
    const io_wait_policy& policy) noexcept {
    if (policy.mode != wait_mode::timeout) {
        return {};
    }

    const auto milliseconds = policy.timeout.count();
    const auto max_seconds = static_cast<std::int64_t>(
        std::numeric_limits<time_t>::max());
    if (milliseconds / 1000 > max_seconds) {
        return make_error(error_code::invalid_argument);
    }
    const timeval value{
        static_cast<time_t>(milliseconds / 1000),
        static_cast<suseconds_t>((milliseconds % 1000) * 1000)};
    if (setsockopt(socket, SOL_SOCKET, option, &value, sizeof(value)) != 0) {
        return make_error(error_code::platform_error, errno);
    }
    return {};
}

[[nodiscard]] error configure_socket(
    const int socket,
    const udp_socket_options& options) noexcept {
    if (options.receive_buffer_bytes != 0) {
        const auto size = static_cast<int>(options.receive_buffer_bytes);
        if (setsockopt(socket, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size)) != 0) {
            return make_error(error_code::platform_error, errno);
        }
    }
    if (options.send_buffer_bytes != 0) {
        const auto size = static_cast<int>(options.send_buffer_bytes);
        if (setsockopt(socket, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size)) != 0) {
            return make_error(error_code::platform_error, errno);
        }
    }

    if (options.receive_wait.mode == wait_mode::non_blocking ||
        options.send_wait.mode == wait_mode::non_blocking) {
        const auto flags = fcntl(socket, F_GETFL, 0);
        if (flags == -1 || fcntl(socket, F_SETFL, flags | O_NONBLOCK) == -1) {
            return make_error(error_code::platform_error, errno);
        }
    }

    const auto receive_timeout = configure_timeout(
        socket, SO_RCVTIMEO, options.receive_wait);
    if (receive_timeout) {
        return receive_timeout;
    }
    return configure_timeout(socket, SO_SNDTIMEO, options.send_wait);
}

[[nodiscard]] result<socket_handle> make_socket(
    const udp_socket_options& options) noexcept {
    const auto socket = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket == -1) {
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, errno));
    }
    const auto configuration_error = configure_socket(socket, options);
    if (configuration_error) {
        static_cast<void>(::close(socket));
        return result<socket_handle>::failure(configuration_error);
    }
    return result<socket_handle>::success(static_cast<socket_handle>(socket));
}

[[nodiscard]] endpoint endpoint_from_ipv4(const sockaddr_in& address) {
    char text[INET_ADDRSTRLEN]{};
    const char* converted = inet_ntop(
        AF_INET, &address.sin_addr, text, static_cast<socklen_t>(sizeof(text)));
    endpoint result;
    result.family = address_family::ipv4;
    result.address = converted == nullptr ? "" : converted;
    result.port = ntohs(address.sin_port);
    return result;
}

} // namespace

result<socket_handle> open_sender_socket(
    const udp_sender_config& config,
    sender_target& target) noexcept {
    const auto destination = make_ipv4_address(config.destination, true);
    if (!destination) {
        return result<socket_handle>::failure(destination.error_value());
    }

    const auto socket_result = make_socket(config.socket);
    if (!socket_result) {
        return socket_result;
    }
    const auto socket = native_socket(socket_result.value());

    if (config.local_endpoint.has_value()) {
        const auto local = make_ipv4_address(*config.local_endpoint, false);
        if (!local) {
            static_cast<void>(::close(socket));
            return result<socket_handle>::failure(local.error_value());
        }
        if (bind(socket,
                 reinterpret_cast<const sockaddr*>(&local.value()),
                 static_cast<socklen_t>(sizeof(sockaddr_in))) != 0) {
            const auto error_number = errno;
            static_cast<void>(::close(socket));
            return result<socket_handle>::failure(
                make_error(error_code::platform_error, error_number));
        }
    }

    if (config.connect_to_destination &&
        connect(socket,
                reinterpret_cast<const sockaddr*>(&destination.value()),
                static_cast<socklen_t>(sizeof(sockaddr_in))) != 0) {
        const auto error_number = errno;
        static_cast<void>(::close(socket));
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }

    static_assert(sizeof(sockaddr_in) <= 128);
    std::memcpy(
        target.address_bytes.data(), &destination.value(), sizeof(sockaddr_in));
    target.address_size = sizeof(sockaddr_in);
    target.connected = config.connect_to_destination;
    return socket_result;
}

result<socket_handle> open_receiver_socket(
    const udp_receiver_config& config,
    endpoint& local_endpoint) noexcept {
    const auto local = make_ipv4_address(config.local_endpoint, false);
    if (!local) {
        return result<socket_handle>::failure(local.error_value());
    }

    const auto socket_result = make_socket(config.socket);
    if (!socket_result) {
        return socket_result;
    }
    const auto socket = native_socket(socket_result.value());
    if (bind(socket,
             reinterpret_cast<const sockaddr*>(&local.value()),
             static_cast<socklen_t>(sizeof(sockaddr_in))) != 0) {
        const auto error_number = errno;
        static_cast<void>(::close(socket));
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }

    sockaddr_in bound{};
    socklen_t bound_size = static_cast<socklen_t>(sizeof(bound));
    if (getsockname(socket, reinterpret_cast<sockaddr*>(&bound), &bound_size) != 0) {
        const auto error_number = errno;
        static_cast<void>(::close(socket));
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }
    local_endpoint = endpoint_from_ipv4(bound);
    return socket_result;
}

send_result send_datagram(
    const socket_handle socket,
    const sender_target& target,
    const std::span<const std::byte> payload,
    const wait_mode wait) noexcept {
    ssize_t sent = -1;
    do {
        if (target.connected) {
            sent = send(
                native_socket(socket), payload.data(), payload.size(), 0);
        } else {
            sockaddr_in destination{};
            if (target.address_size != sizeof(destination)) {
                return {make_error(error_code::invalid_endpoint), 0};
            }
            std::memcpy(&destination, target.address_bytes.data(), sizeof(destination));
            sent = sendto(native_socket(socket),
                          payload.data(),
                          payload.size(),
                          0,
                          reinterpret_cast<const sockaddr*>(&destination),
                          static_cast<socklen_t>(sizeof(destination)));
        }
    } while (sent == -1 && errno == EINTR);

    if (sent == -1) {
        return {socket_error(errno, wait), 0};
    }
    return {{}, static_cast<std::size_t>(sent)};
}

receive_result receive_datagram(
    const socket_handle socket,
    const std::span<std::byte> buffer,
    const bool report_source_endpoint,
    const wait_mode wait) noexcept {
    std::byte empty_buffer{};
    iovec data{buffer.empty() ? &empty_buffer : buffer.data(), buffer.size()};
    sockaddr_in source_address{};
    msghdr message{};
    message.msg_name = &source_address;
    message.msg_namelen = static_cast<socklen_t>(sizeof(source_address));
    message.msg_iov = &data;
    message.msg_iovlen = 1;

    ssize_t received = -1;
    do {
        received = recvmsg(native_socket(socket), &message, 0);
    } while (received == -1 && errno == EINTR);

    if (received == -1) {
        return {socket_error(errno, wait), 0, 0, {}};
    }

    const auto received_bytes = static_cast<std::size_t>(received);
    const auto copied_bytes = std::min(received_bytes, buffer.size());
    endpoint source;
    if (report_source_endpoint) {
        source = endpoint_from_ipv4(source_address);
    }
    if ((message.msg_flags & MSG_TRUNC) != 0) {
        return {make_error(error_code::truncated), copied_bytes, received_bytes, std::move(source)};
    }
    return {{}, copied_bytes, received_bytes, std::move(source)};
}

void close_socket(const socket_handle socket) noexcept {
    const auto native = native_socket(socket);
    static_cast<void>(shutdown(native, SHUT_RDWR));
    static_cast<void>(::close(native));
}

} // namespace udp_rtp::net::detail
