#include "udp_socket_detail.hpp"

#include <algorithm>
#include <cstring>
#include <mutex>

#include <winsock2.h>
#include <ws2tcpip.h>

namespace udp_rtp::net::detail {
namespace {

std::mutex winsock_mutex;
std::size_t winsock_references{0};

[[nodiscard]] SOCKET native_socket(const socket_handle socket) noexcept {
    return static_cast<SOCKET>(socket);
}

[[nodiscard]] error acquire_winsock() noexcept {
    std::lock_guard lock(winsock_mutex);
    if (winsock_references == 0) {
        WSADATA data{};
        const auto status = WSAStartup(MAKEWORD(2, 2), &data);
        if (status != 0) {
            return make_error(error_code::platform_error, status);
        }
    }
    ++winsock_references;
    return {};
}

void release_winsock() noexcept {
    std::lock_guard lock(winsock_mutex);
    if (winsock_references == 0) {
        return;
    }
    --winsock_references;
    if (winsock_references == 0) {
        static_cast<void>(WSACleanup());
    }
}

[[nodiscard]] error socket_error(const int error_number, const wait_mode wait) noexcept {
    if (error_number == WSAETIMEDOUT) {
        return make_error(error_code::timeout, error_number);
    }
    if (error_number == WSAEWOULDBLOCK) {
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
    if (InetPtonA(AF_INET, value.address.c_str(), &address.sin_addr) != 1) {
        return result<sockaddr_in>::failure(make_error(error_code::invalid_endpoint));
    }
    return result<sockaddr_in>::success(address);
}

[[nodiscard]] error configure_timeout(
    const SOCKET socket,
    const int option,
    const io_wait_policy& policy) noexcept {
    if (policy.mode != wait_mode::timeout) {
        return {};
    }
    const auto timeout = static_cast<DWORD>(policy.timeout.count());
    if (setsockopt(socket,
                   SOL_SOCKET,
                   option,
                   reinterpret_cast<const char*>(&timeout),
                   static_cast<int>(sizeof(timeout))) == SOCKET_ERROR) {
        return make_error(error_code::platform_error, WSAGetLastError());
    }
    return {};
}

[[nodiscard]] error configure_socket(
    const SOCKET socket,
    const udp_socket_options& options) noexcept {
    if (options.receive_buffer_bytes != 0) {
        const auto size = static_cast<int>(options.receive_buffer_bytes);
        if (setsockopt(socket,
                       SOL_SOCKET,
                       SO_RCVBUF,
                       reinterpret_cast<const char*>(&size),
                       static_cast<int>(sizeof(size))) == SOCKET_ERROR) {
            return make_error(error_code::platform_error, WSAGetLastError());
        }
    }
    if (options.send_buffer_bytes != 0) {
        const auto size = static_cast<int>(options.send_buffer_bytes);
        if (setsockopt(socket,
                       SOL_SOCKET,
                       SO_SNDBUF,
                       reinterpret_cast<const char*>(&size),
                       static_cast<int>(sizeof(size))) == SOCKET_ERROR) {
            return make_error(error_code::platform_error, WSAGetLastError());
        }
    }
    if (options.receive_wait.mode == wait_mode::non_blocking ||
        options.send_wait.mode == wait_mode::non_blocking) {
        u_long enabled = 1;
        if (ioctlsocket(socket, FIONBIO, &enabled) == SOCKET_ERROR) {
            return make_error(error_code::platform_error, WSAGetLastError());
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
    const auto startup_error = acquire_winsock();
    if (startup_error) {
        return result<socket_handle>::failure(startup_error);
    }
    const auto socket = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket == INVALID_SOCKET) {
        const auto error_number = WSAGetLastError();
        release_winsock();
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }
    const auto configuration_error = configure_socket(socket, options);
    if (configuration_error) {
        static_cast<void>(closesocket(socket));
        release_winsock();
        return result<socket_handle>::failure(configuration_error);
    }
    return result<socket_handle>::success(static_cast<socket_handle>(socket));
}

[[nodiscard]] endpoint endpoint_from_ipv4(const sockaddr_in& address) {
    char text[INET_ADDRSTRLEN]{};
    endpoint result;
    result.family = address_family::ipv4;
    const auto* converted = InetNtopA(
        AF_INET, const_cast<IN_ADDR*>(&address.sin_addr), text, INET_ADDRSTRLEN);
    result.address = converted == nullptr ? "" : converted;
    result.port = ntohs(address.sin_port);
    return result;
}

void close_after_open_failure(const SOCKET socket) noexcept {
    static_cast<void>(closesocket(socket));
    release_winsock();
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
            close_after_open_failure(socket);
            return result<socket_handle>::failure(local.error_value());
        }
        if (bind(socket,
                 reinterpret_cast<const sockaddr*>(&local.value()),
                 static_cast<int>(sizeof(sockaddr_in))) == SOCKET_ERROR) {
            const auto error_number = WSAGetLastError();
            close_after_open_failure(socket);
            return result<socket_handle>::failure(
                make_error(error_code::platform_error, error_number));
        }
    }
    if (config.connect_to_destination &&
        connect(socket,
                reinterpret_cast<const sockaddr*>(&destination.value()),
                static_cast<int>(sizeof(sockaddr_in))) == SOCKET_ERROR) {
        const auto error_number = WSAGetLastError();
        close_after_open_failure(socket);
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }

    static_assert(sizeof(sockaddr_in) <= 128);
    std::memcpy(target.address_bytes.data(), &destination.value(), sizeof(sockaddr_in));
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
             static_cast<int>(sizeof(sockaddr_in))) == SOCKET_ERROR) {
        const auto error_number = WSAGetLastError();
        close_after_open_failure(socket);
        return result<socket_handle>::failure(
            make_error(error_code::platform_error, error_number));
    }
    sockaddr_in bound{};
    int bound_size = static_cast<int>(sizeof(bound));
    if (getsockname(socket, reinterpret_cast<sockaddr*>(&bound), &bound_size) == SOCKET_ERROR) {
        const auto error_number = WSAGetLastError();
        close_after_open_failure(socket);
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
    int sent = SOCKET_ERROR;
    if (target.connected) {
        sent = send(native_socket(socket),
                    reinterpret_cast<const char*>(payload.data()),
                    static_cast<int>(payload.size()),
                    0);
    } else {
        sockaddr_in destination{};
        if (target.address_size != sizeof(destination)) {
            return {make_error(error_code::invalid_endpoint), 0};
        }
        std::memcpy(&destination, target.address_bytes.data(), sizeof(destination));
        sent = sendto(native_socket(socket),
                      reinterpret_cast<const char*>(payload.data()),
                      static_cast<int>(payload.size()),
                      0,
                      reinterpret_cast<const sockaddr*>(&destination),
                      static_cast<int>(sizeof(destination)));
    }
    if (sent == SOCKET_ERROR) {
        return {socket_error(WSAGetLastError(), wait), 0};
    }
    return {{}, static_cast<std::size_t>(sent)};
}

receive_result receive_datagram(
    const socket_handle socket,
    const std::span<std::byte> buffer,
    const bool report_source_endpoint,
    const wait_mode wait) noexcept {
    sockaddr_in source_address{};
    int source_size = static_cast<int>(sizeof(source_address));
    u_long queued_bytes = 0;
    static_cast<void>(ioctlsocket(native_socket(socket), FIONREAD, &queued_bytes));
    const auto received = recvfrom(native_socket(socket),
                                   reinterpret_cast<char*>(buffer.data()),
                                   static_cast<int>(buffer.size()),
                                   0,
                                   reinterpret_cast<sockaddr*>(&source_address),
                                   &source_size);
    endpoint source;
    if (report_source_endpoint) {
        source = endpoint_from_ipv4(source_address);
    }
    if (received == SOCKET_ERROR) {
        const auto error_number = WSAGetLastError();
        if (error_number == WSAEMSGSIZE) {
            return {make_error(error_code::truncated, error_number),
                    buffer.size(),
                    (std::max)(buffer.size(), static_cast<std::size_t>(queued_bytes)),
                    std::move(source)};
        }
        return {socket_error(error_number, wait), 0, 0, {}};
    }
    return {{},
            static_cast<std::size_t>(received),
            static_cast<std::size_t>(received),
            std::move(source)};
}

void close_socket(const socket_handle socket) noexcept {
    const auto native = native_socket(socket);
    static_cast<void>(shutdown(native, SD_BOTH));
    static_cast<void>(closesocket(native));
    release_winsock();
}

} // namespace udp_rtp::net::detail
