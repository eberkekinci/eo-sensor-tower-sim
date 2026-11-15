#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <span>
#include <string_view>
#include <thread>
#include <vector>

#include "udp_cli_support.hpp"

#include "udp_rtp/common/error.hpp"
#include "udp_rtp/net/udp_sender.hpp"

namespace {

using namespace udp_rtp::net;

struct options {
    endpoint destination{address_family::ipv4, "", 0};
    endpoint local{address_family::ipv4, "0.0.0.0", 0};
    std::size_t datagram_size{512};
    std::size_t socket_buffer{0};
    std::size_t path_mtu{1500};
    std::uint64_t count{1};
    std::uint64_t rate{1000};
    std::uint64_t stats_interval{1};
    std::uint64_t seed{0};
    bool bind_local{false};
    bool continuous{false};
    bool test_protocol{false};
    bool allow_fragmentation{false};
    udp_test_pattern pattern{udp_test_pattern::incrementing};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " --destination IPV4 --port PORT [options]\n\n"
        << "Send arbitrary UDP datagrams with deterministic payload data.\n"
        << "--test-protocol adds the optional 20-byte diagnostic header.\n\nOptions:\n"
        << "  --destination IPV4       Required destination IPv4 address\n"
        << "  --port PORT              Required destination port\n"
        << "  --datagram-size BYTES    Total UDP payload bytes (default: 512)\n"
        << "  --count N | --continuous Datagrams to send (default: 1)\n"
        << "  --rate PPS               Target packets/sec; 0 is unlimited (default: 1000)\n"
        << "  --test-protocol          Enable diagnostic header and pattern\n"
        << "  --pattern incrementing|prng  Pattern (default: incrementing)\n"
        << "  --seed N                 PRNG seed (default: 0)\n"
        << "  --path-mtu BYTES         No-fragment path MTU (default: 1500)\n"
        << "  --allow-fragmentation    Permit OS-level IP fragmentation\n"
        << "  --socket-buffer BYTES    Set SO_SNDBUF\n"
        << "  --bind IPV4 --bind-port PORT  Optional local endpoint\n"
        << "  --stats-interval SECONDS Periodic stats (default: 1)\n"
        << "  --help                   Show this help\n";
}

bool next_value(int argc, char* argv[], int& index, std::string_view option,
                std::string_view& value) {
    if (++index >= argc) {
        std::cerr << "missing value for " << option << '\n';
        return false;
    }
    value = argv[index];
    return true;
}

bool parse(int argc, char* argv[], options& value) {
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        std::string_view argument;
        if (option == "--help") {
            usage(argv[0]);
            return false;
        }
        if (option == "--continuous") {
            value.continuous = true;
        } else if (option == "--test-protocol") {
            value.test_protocol = true;
        } else if (option == "--allow-fragmentation") {
            value.allow_fragmentation = true;
        } else if (option == "--destination" && next_value(argc, argv, index, option, argument)) {
            value.destination.address = argument;
        } else if (option == "--port" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_port(argument, value.destination.port)) {
                udp_rtp::apps::print_option_error(option, "expected port 1..65535"); return false;
            }
        } else if (option == "--datagram-size" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_size(argument, value.datagram_size)) {
                udp_rtp::apps::print_option_error(option, "expected byte count"); return false;
            }
        } else if (option == "--count" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.count)) {
                udp_rtp::apps::print_option_error(option, "expected unsigned integer"); return false;
            }
        } else if (option == "--rate" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.rate) || value.rate > 1'000'000'000ULL) {
                udp_rtp::apps::print_option_error(option, "expected 0..1000000000"); return false;
            }
        } else if (option == "--pattern" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_pattern(argument, value.pattern)) {
                udp_rtp::apps::print_option_error(option, "expected incrementing or prng"); return false;
            }
        } else if (option == "--seed" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.seed)) {
                udp_rtp::apps::print_option_error(option, "expected unsigned integer"); return false;
            }
        } else if (option == "--path-mtu" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_size(argument, value.path_mtu)) {
                udp_rtp::apps::print_option_error(option, "expected byte count"); return false;
            }
        } else if (option == "--socket-buffer" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_size(argument, value.socket_buffer)) {
                udp_rtp::apps::print_option_error(option, "expected byte count"); return false;
            }
        } else if (option == "--bind" && next_value(argc, argv, index, option, argument)) {
            value.local.address = argument; value.bind_local = true;
        } else if (option == "--bind-port" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_port(argument, value.local.port, true)) {
                udp_rtp::apps::print_option_error(option, "expected port 0..65535"); return false;
            }
            value.bind_local = true;
        } else if (option == "--stats-interval" && next_value(argc, argv, index, option, argument)) {
            if (!udp_rtp::apps::parse_u64(argument, value.stats_interval) || value.stats_interval == 0) {
                udp_rtp::apps::print_option_error(option, "expected positive seconds"); return false;
            }
        } else {
            std::cerr << "unknown or incomplete option: " << option << '\n';
            return false;
        }
    }
    if (value.destination.address.empty() || value.destination.port == 0) {
        std::cerr << "--destination and --port are required\n"; return false;
    }
    if (value.datagram_size > 65'507) {
        std::cerr << "--datagram-size exceeds the IPv4 UDP payload limit\n"; return false;
    }
    if (value.test_protocol && value.datagram_size < udp_test_header_bytes) {
        std::cerr << "--datagram-size must be at least " << udp_test_header_bytes
                  << " with --test-protocol\n"; return false;
    }
    if (value.stats_interval > 9'223'372'036'854'775ULL) {
        std::cerr << "--stats-interval is too large\n"; return false;
    }
    return true;
}

void print_stats(const udp_sender& sender, std::uint64_t generated) {
    const auto counters = sender.counters();
    std::cout << "sender packets=" << counters.packets << " bytes=" << counters.bytes
              << " errors=" << counters.errors << " generated=" << generated << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    options value;
    if (!parse(argc, argv, value)) {
        return argc > 1 && std::string_view{argv[1]} == "--help" ? 0 : 2;
    }
    udp_sender_config config;
    config.destination = value.destination;
    config.socket.path_mtu_bytes = value.path_mtu;
    config.socket.send_buffer_bytes = value.socket_buffer;
    config.socket.fragmentation = value.allow_fragmentation
        ? fragmentation_policy::allow_ip_fragmentation
        : fragmentation_policy::avoid_ip_fragmentation;
    if (value.bind_local) { config.local_endpoint = value.local; }
    udp_sender sender;
    const auto opened = sender.open(config);
    if (!opened) {
        std::cerr << "udp_sender open failed: " << udp_rtp::error_name(opened.error_value().code) << '\n';
        return 1;
    }
    std::vector<std::byte> packet(value.datagram_size);
    const auto header_bytes = value.test_protocol ? udp_test_header_bytes : std::size_t{0};
    const auto payload = std::span<std::byte>{packet}.subspan(header_bytes);
    const auto period = value.rate == 0 ? std::chrono::nanoseconds{0} :
        std::chrono::nanoseconds{static_cast<std::int64_t>(1'000'000'000ULL / value.rate)};
    auto next_send = std::chrono::steady_clock::now();
    auto next_stats = next_send + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
    std::uint64_t sequence{0};
    std::uint64_t generated{0};
    while (value.continuous || generated < value.count) {
        if (value.test_protocol) {
            const udp_test_header header{value.pattern, sequence, static_cast<std::uint32_t>(payload.size())};
            if (!serialize_udp_test_header(header, packet)) {
                std::cerr << "udp_sender internal header serialization failed\n"; return 1;
            }
        }
        generate_udp_test_pattern(payload, value.pattern, sequence, value.seed);
        const auto sent = sender.send(packet);
        if (!sent) {
            std::cerr << "udp_sender send failed: " << udp_rtp::error_name(sent.error_value.code) << '\n'; return 1;
        }
        ++generated; ++sequence;
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_stats) {
            print_stats(sender, generated);
            next_stats = now + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
        }
        if (period.count() != 0) {
            next_send += period;
            if (next_send > now) { std::this_thread::sleep_until(next_send); }
            else { next_send = now; }
        }
    }
    print_stats(sender, generated);
    return 0;
}
