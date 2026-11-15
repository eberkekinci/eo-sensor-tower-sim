#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"

#include <atomic>
#include <cstdint>
#include <limits>
#include <new>
#include <utility>

#include "udp_socket_detail.hpp"

namespace udp_rtp::net {
namespace {

[[nodiscard]] error validate_wait_policy(const io_wait_policy& policy) noexcept {
    if (policy.timeout.count() < 0 ||
        (policy.mode == wait_mode::timeout &&
         (policy.timeout.count() == 0 ||
          policy.timeout.count() >
              static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max())))) {
        return make_error(error_code::invalid_argument);
    }
    return {};
}

[[nodiscard]] error validate_socket_options(
    const udp_socket_options& options) noexcept {
    if (options.receive_buffer_bytes >
            static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        options.send_buffer_bytes >
            static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return make_error(error_code::invalid_argument);
    }

    const auto size_limits = calculate_udp_packet_size_limits(
        {address_family::ipv4, options.path_mtu_bytes, options.fragmentation});
    if (!size_limits) {
        return size_limits.error_value();
    }

    const auto receive_wait_error = validate_wait_policy(options.receive_wait);
    if (receive_wait_error) {
        return receive_wait_error;
    }
    return validate_wait_policy(options.send_wait);
}

struct atomic_socket_counters {
    std::atomic<std::uint64_t> packets{0};
    std::atomic<std::uint64_t> bytes{0};
    std::atomic<std::uint64_t> errors{0};

    [[nodiscard]] socket_counters snapshot() const noexcept {
        return {packets.load(std::memory_order_relaxed),
                bytes.load(std::memory_order_relaxed),
                errors.load(std::memory_order_relaxed)};
    }
};

} // namespace

class udp_sender::implementation {
public:
    std::atomic<detail::socket_handle> socket{detail::invalid_socket_handle};
    std::atomic<bool> closed{false};
    udp_packet_size_limits packet_size_limits{};
    detail::sender_target target{};
    wait_mode send_wait_mode{wait_mode::blocking};
    atomic_socket_counters counters{};
};

udp_sender::udp_sender() noexcept = default;
udp_sender::~udp_sender() {
    close();
}
udp_sender::udp_sender(udp_sender&& other) noexcept = default;
udp_sender& udp_sender::operator=(udp_sender&& other) noexcept = default;

result<void> udp_sender::open(const udp_sender_config& config) noexcept {
    if (is_open()) {
        return result<void>::failure(make_error(error_code::already_open));
    }

    const auto options_error = validate_socket_options(config.socket);
    if (options_error) {
        return result<void>::failure(options_error);
    }
    if (config.destination.family != address_family::ipv4) {
        return result<void>::failure(
            make_error(error_code::unsupported_address_family));
    }
    if (config.local_endpoint.has_value() &&
        config.local_endpoint->family != config.destination.family) {
        return result<void>::failure(make_error(error_code::invalid_endpoint));
    }

    detail::sender_target target;
    const auto socket_result = detail::open_sender_socket(config, target);
    if (!socket_result) {
        return result<void>::failure(socket_result.error_value());
    }

    if (!implementation_) {
        implementation_.reset(new (std::nothrow) implementation{});
        if (!implementation_) {
            detail::close_socket(socket_result.value());
            return result<void>::failure(make_error(error_code::platform_error));
        }
    }

    const auto size_limits = calculate_udp_packet_size_limits(
        {config.destination.family,
         config.socket.path_mtu_bytes,
         config.socket.fragmentation});
    if (!size_limits) {
        detail::close_socket(socket_result.value());
        return result<void>::failure(size_limits.error_value());
    }

    implementation_->packet_size_limits = size_limits.value();
    implementation_->target = target;
    implementation_->send_wait_mode = config.socket.send_wait.mode;
    implementation_->closed.store(false, std::memory_order_release);
    implementation_->socket.store(socket_result.value(), std::memory_order_release);
    return result<void>::success();
}

send_result udp_sender::send(const std::span<const std::byte> payload) noexcept {
    if (!implementation_) {
        return {make_error(error_code::not_open), 0};
    }

    const auto socket = implementation_->socket.load(std::memory_order_acquire);
    if (socket == detail::invalid_socket_handle) {
        return {make_error(implementation_->closed.load(std::memory_order_acquire)
                               ? error_code::closed
                               : error_code::not_open),
                0};
    }
    if (payload.size() > implementation_->packet_size_limits.max_udp_payload_bytes) {
        implementation_->counters.errors.fetch_add(1, std::memory_order_relaxed);
        return {make_error(error_code::datagram_too_large), 0};
    }

    const auto sent = detail::send_datagram(
        socket, implementation_->target, payload, implementation_->send_wait_mode);
    if (sent) {
        implementation_->counters.packets.fetch_add(1, std::memory_order_relaxed);
        implementation_->counters.bytes.fetch_add(
            static_cast<std::uint64_t>(sent.bytes_sent), std::memory_order_relaxed);
    } else {
        implementation_->counters.errors.fetch_add(1, std::memory_order_relaxed);
    }
    return sent;
}

void udp_sender::close() noexcept {
    if (!implementation_) {
        return;
    }
    implementation_->closed.store(true, std::memory_order_release);
    const auto socket = implementation_->socket.exchange(
        detail::invalid_socket_handle, std::memory_order_acq_rel);
    if (socket != detail::invalid_socket_handle) {
        detail::close_socket(socket);
    }
}

bool udp_sender::is_open() const noexcept {
    return implementation_ &&
           implementation_->socket.load(std::memory_order_acquire) !=
               detail::invalid_socket_handle;
}

socket_counters udp_sender::counters() const noexcept {
    return implementation_ ? implementation_->counters.snapshot() : socket_counters{};
}

class udp_receiver::implementation {
public:
    std::atomic<detail::socket_handle> socket{detail::invalid_socket_handle};
    std::atomic<bool> closed{false};
    endpoint local_endpoint{};
    bool report_source_endpoint{false};
    wait_mode receive_wait_mode{wait_mode::blocking};
    atomic_socket_counters counters{};
};

udp_receiver::udp_receiver() noexcept = default;
udp_receiver::~udp_receiver() {
    close();
}
udp_receiver::udp_receiver(udp_receiver&& other) noexcept = default;
udp_receiver& udp_receiver::operator=(udp_receiver&& other) noexcept = default;

result<void> udp_receiver::open(const udp_receiver_config& config) noexcept {
    if (is_open()) {
        return result<void>::failure(make_error(error_code::already_open));
    }

    const auto options_error = validate_socket_options(config.socket);
    if (options_error) {
        return result<void>::failure(options_error);
    }
    if (config.local_endpoint.family != address_family::ipv4) {
        return result<void>::failure(
            make_error(error_code::unsupported_address_family));
    }

    endpoint bound_endpoint;
    const auto socket_result = detail::open_receiver_socket(config, bound_endpoint);
    if (!socket_result) {
        return result<void>::failure(socket_result.error_value());
    }

    if (!implementation_) {
        implementation_.reset(new (std::nothrow) implementation{});
        if (!implementation_) {
            detail::close_socket(socket_result.value());
            return result<void>::failure(make_error(error_code::platform_error));
        }
    }

    implementation_->local_endpoint = std::move(bound_endpoint);
    implementation_->report_source_endpoint = config.report_source_endpoint;
    implementation_->receive_wait_mode = config.socket.receive_wait.mode;
    implementation_->closed.store(false, std::memory_order_release);
    implementation_->socket.store(socket_result.value(), std::memory_order_release);
    return result<void>::success();
}

receive_result udp_receiver::receive(const std::span<std::byte> buffer) noexcept {
    if (!implementation_) {
        return {make_error(error_code::not_open), 0, 0, {}};
    }
    if (buffer.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return {make_error(error_code::invalid_argument), 0, 0, {}};
    }

    const auto socket = implementation_->socket.load(std::memory_order_acquire);
    if (socket == detail::invalid_socket_handle) {
        return {make_error(implementation_->closed.load(std::memory_order_acquire)
                               ? error_code::closed
                               : error_code::not_open),
                0,
                0,
                {}};
    }

    auto received = detail::receive_datagram(
        socket,
        buffer,
        implementation_->report_source_endpoint,
        implementation_->receive_wait_mode);
    // Datagram shutdown can wake a blocked POSIX receive with a zero-length
    // success result rather than a native error. Once close is published, that
    // wakeup is always reported through the portable closed outcome.
    if (implementation_->closed.load(std::memory_order_acquire)) {
        return {make_error(error_code::closed), 0, 0, {}};
    }
    if (received) {
        implementation_->counters.packets.fetch_add(1, std::memory_order_relaxed);
        implementation_->counters.bytes.fetch_add(
            static_cast<std::uint64_t>(received.bytes_received),
            std::memory_order_relaxed);
    } else {
        implementation_->counters.errors.fetch_add(1, std::memory_order_relaxed);
    }
    return received;
}

void udp_receiver::close() noexcept {
    if (!implementation_) {
        return;
    }
    // Publish closure before invalidating the descriptor. A concurrent receive
    // can then translate the native close error into the portable closed result.
    implementation_->closed.store(true, std::memory_order_release);
    const auto socket = implementation_->socket.exchange(
        detail::invalid_socket_handle, std::memory_order_acq_rel);
    if (socket != detail::invalid_socket_handle) {
        detail::close_socket(socket);
    }
}

bool udp_receiver::is_open() const noexcept {
    return implementation_ &&
           implementation_->socket.load(std::memory_order_acquire) !=
               detail::invalid_socket_handle;
}

socket_counters udp_receiver::counters() const noexcept {
    return implementation_ ? implementation_->counters.snapshot() : socket_counters{};
}

endpoint udp_receiver::local_endpoint() const {
    return implementation_ ? implementation_->local_endpoint : endpoint{};
}

} // namespace udp_rtp::net
