#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <span>
#include <string_view>
#include <vector>

#include "udp_cli_support.hpp"

#include "udp_rtp/common/error.hpp"
#include "udp_rtp/net/udp_receiver.hpp"

namespace {

using namespace udp_rtp::net;

struct options {
    endpoint local{address_family::ipv4, "0.0.0.0", 0};
    std::size_t buffer_size{65'507};
    std::size_t socket_buffer{0};
    std::uint64_t count{0};
    std::uint64_t duration{0};
    std::uint64_t stats_interval{1};
    std::uint64_t seed{0};
    bool test_protocol{false};
    udp_test_pattern pattern{udp_test_pattern::incrementing};
};

struct stats {
    std::uint64_t datagrams{0};
    std::uint64_t bytes{0};
    std::uint64_t invalid{0};
    std::uint64_t truncated{0};
    std::uint64_t transport_errors{0};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " --port PORT [options]\n\n"
        << "Receive arbitrary UDP datagrams. --test-protocol validates the optional\n"
        << "udp_sender diagnostic header and deterministic payload.\n\nOptions:\n"
        << "  --port PORT              Required local port\n"
        << "  --bind IPV4              Local IPv4 address (default: 0.0.0.0)\n"
        << "  --buffer-size BYTES      Reusable receive buffer (default: 65507)\n"
        << "  --count N                Stop after N datagrams; 0 means continuous\n"
        << "  --duration SECONDS       Stop after this duration\n"
        << "  --test-protocol          Validate diagnostic header and pattern\n"
        << "  --pattern incrementing|prng  Pattern (default: incrementing)\n"
        << "  --seed N                 Expected PRNG seed (default: 0)\n"
        << "  --socket-buffer BYTES    Set SO_RCVBUF\n"
        << "  --stats-interval SECONDS Periodic stats (default: 1)\n"
        << "  --help                   Show this help\n";
}

bool next_value(int argc, char* argv[], int& index, std::string_view option,
                std::string_view& value) {
    if (++index >= argc) {
        std::cerr << "missing value for " << option << '\n'; return false;
    }
    value = argv[index]; return true;
}

bool parse(int argc, char* argv[], options& value) {
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        std::string_view argument;
        if (option == "--help") { usage(argv[0]); return false; }
        if (option == "--test-protocol") {
            value.test_protocol = true;
        } else if (option == "--port" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_port(argument, value.local.port)) {
                udp_rtp::apps::print_option_error(option, "expected port 1..65535"); return false;
            }
        } else if (option == "--bind" && next_value(argc, argv, index, option, argument)) {
            value.local.address = argument;
        } else if (option == "--buffer-size" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_size(argument, value.buffer_size) || value.buffer_size == 0) {
                udp_rtp::apps::print_option_error(option, "expected positive byte count"); return false;
            }
        } else if (option == "--count" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.count)) {
                udp_rtp::apps::print_option_error(option, "expected unsigned integer"); return false;
            }
        } else if (option == "--duration" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.duration) || value.duration == 0) {
                udp_rtp::apps::print_option_error(option, "expected positive seconds"); return false;
            }
        } else if (option == "--pattern" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_pattern(argument, value.pattern)) {
                udp_rtp::apps::print_option_error(option, "expected incrementing or prng"); return false;
            }
        } else if (option == "--seed" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.seed)) {
                udp_rtp::apps::print_option_error(option, "expected unsigned integer"); return false;
            }
        } else if (option == "--socket-buffer" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_size(argument, value.socket_buffer)) {
                udp_rtp::apps::print_option_error(option, "expected byte count"); return false;
            }
        } else if (option == "--stats-interval" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.stats_interval) || value.stats_interval == 0) {
                udp_rtp::apps::print_option_error(option, "expected positive seconds"); return false;
            }
        } else {
            std::cerr << "unknown or incomplete option: " << option << '\n'; return false;
        }
    }
    if (value.local.port == 0) { std::cerr << "--port is required\n"; return false; }
    if (value.buffer_size > 65'507) {
        std::cerr << "--buffer-size exceeds the IPv4 UDP payload limit\n"; return false;
    }
    if (value.stats_interval > 9'223'372'036'854'775ULL) {
        std::cerr << "--stats-interval is too large\n"; return false;
    }
    return true;
}

void print_stats(const udp_receiver& receiver, const stats& value,
                 const udp_test_sequence_tracker& tracker, bool test_protocol) {
    const auto transport = receiver.counters();
    std::cout << "receiver datagrams=" << value.datagrams << " bytes=" << value.bytes
              << " invalid=" << value.invalid << " truncated=" << value.truncated
              << " transport_errors=" << value.transport_errors
              << " socket_packets=" << transport.packets << " socket_bytes=" << transport.bytes
              << " socket_errors=" << transport.errors;
    if (test_protocol) {
        const auto sequence = tracker.counters();
        std::cout << " duplicates=" << sequence.duplicates
                  << " out_of_order=" << sequence.out_of_order
                  << " inferred_lost=" << sequence.inferred_lost;
    }
    std::cout << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    options value;
    if (!parse(argc, argv, value)) {
        return argc > 1 && std::string_view{argv[1]} == "--help" ? 0 : 2;
    }
    udp_receiver_config config;
    config.local_endpoint = value.local;
    config.socket.receive_buffer_bytes = value.socket_buffer;
    config.socket.receive_wait = {wait_mode::timeout,
        std::chrono::milliseconds{static_cast<std::int64_t>(value.stats_interval * 1000U)}};
    udp_receiver receiver;
    const auto opened = receiver.open(config);
    if (!opened) {
        std::cerr << "udp_receiver open failed: " << udp_rtp::error_name(opened.error_value().code) << '\n';
        return 1;
    }
    std::vector<std::byte> buffer(value.buffer_size);
    stats received_stats;
    udp_test_sequence_tracker tracker;
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = value.duration == 0 ? std::chrono::steady_clock::time_point::max() :
        started + std::chrono::seconds{static_cast<std::int64_t>(value.duration)};
    auto next_stats = started + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
    while ((value.count == 0 || received_stats.datagrams < value.count) &&
           std::chrono::steady_clock::now() < deadline) {
        const auto received = receiver.receive(buffer);
        if (!received) {
            if (received.error_value.code == udp_rtp::error_code::timeout) {
                print_stats(receiver, received_stats, tracker, value.test_protocol);
                next_stats = std::chrono::steady_clock::now() + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
            } else if (received.error_value.code == udp_rtp::error_code::truncated) {
                ++received_stats.truncated; ++received_stats.datagrams;
                received_stats.bytes += received.bytes_received;
            } else {
                ++received_stats.transport_errors;
            }
            continue;
        }
        ++received_stats.datagrams;
        received_stats.bytes += received.bytes_received;
        if (value.test_protocol) {
            const auto datagram = std::span<const std::byte>{buffer}.first(received.bytes_received);
            const auto header = parse_udp_test_datagram(datagram);
            if (!header || header.value().pattern != value.pattern) {
                ++received_stats.invalid;
            } else {
                const auto payload = datagram.subspan(udp_test_header_bytes);
                if (!verify_udp_test_pattern(payload, header.value().pattern, header.value().sequence, value.seed)) {
                    ++received_stats.invalid;
                } else {
                    static_cast<void>(tracker.account(header.value().sequence, payload.size()));
                }
            }
        }
        if (std::chrono::steady_clock::now() >= next_stats) {
            print_stats(receiver, received_stats, tracker, value.test_protocol);
            next_stats = std::chrono::steady_clock::now() + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
        }
    }
    print_stats(receiver, received_stats, tracker, value.test_protocol);
    return received_stats.invalid == 0 && received_stats.transport_errors == 0 ? 0 : 1;
}
