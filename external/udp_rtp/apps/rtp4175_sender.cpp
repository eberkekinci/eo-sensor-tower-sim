#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "rtp4175_cli_support.hpp"

#include "udp_rtp/common/error.hpp"
#include "udp_rtp/net/udp_sender.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rfc4175_udp.hpp"
#include "udp_rtp/sdp/sdp.hpp"
#include "udp_rtp/video/test_pattern.hpp"

namespace {

using namespace udp_rtp;
using namespace udp_rtp::net;

volatile std::sig_atomic_t stop_requested{0};

void request_stop(int) noexcept { stop_requested = 1; }

video::video_stream_format default_format() noexcept {
    video::video_stream_format format;
    format.width = 640;
    format.height = 480;
    format.frame_rate = {30, 1};
    return format;
}

struct options {
    endpoint destination{address_family::ipv4, "", 0};
    endpoint local{address_family::ipv4, "0.0.0.0", 0};
    video::video_stream_format format{default_format()};
    std::size_t path_mtu{1500};
    std::size_t socket_buffer{0};
    std::uint64_t frame_count{1};
    std::uint64_t stats_interval{1};
    std::uint8_t payload_type{96};
    std::uint32_t ssrc{0x41750001U};
    std::string sdp_output;
    bool bind_local{false};
    bool continuous{false};
    bool pacing{true};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " --destination IPV4 --port PORT [options]\n\n"
        << "Send deterministic progressive YUYV test frames as RFC 4175 RTP over UDP.\n\n"
        << "Options:\n"
        << "  --destination IPV4       Required destination IPv4 address\n"
        << "  --port PORT              Required destination port\n"
        << "  --bind IPV4 --bind-port PORT  Optional local endpoint\n"
        << "  --width PIXELS           Frame width, must be even (default: 640)\n"
        << "  --height PIXELS          Frame height (default: 480)\n"
        << "  --fps RATE               Integer or numerator/denominator (default: 30/1)\n"
        << "  --fps-num N --fps-den N  Equivalent explicit rational-rate form\n"
        << "  --payload-type PT        RTP payload type 0..127 (default: 96)\n"
        << "  --ssrc VALUE             RTP SSRC decimal value\n"
        << "  --path-mtu BYTES         Path MTU, no IP fragmentation (default: 1500)\n"
        << "  --socket-buffer BYTES    Set SO_SNDBUF\n"
        << "  --count N | --continuous Frames to send (default: 1)\n"
        << "  --pattern position       Deterministic frame pattern (default: position)\n"
        << "  --pacing on|off          Enable/disable frame pacing (default: on)\n"
        << "  --no-pacing              Alias for --pacing off\n"
        << "  --sdp-out FILE           Write matching SDP before sending\n"
        << "  --stats-interval SECONDS Periodic stats interval (default: 1)\n"
        << "  --help                   Show this help\n";
}

bool next_value(int argc, char* argv[], int& index, const std::string_view option,
                std::string_view& value) {
    if (++index >= argc) { std::cerr << "missing value for " << option << '\n'; return false; }
    value = argv[index]; return true;
}

bool parse(int argc, char* argv[], options& value) {
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        std::string_view argument;
        if (option == "--help") { usage(argv[0]); return false; }
        if (option == "--continuous") { value.continuous = true;
        } else if (option == "--no-pacing") { value.pacing = false;
        } else if (option == "--pacing" && next_value(argc, argv, index, option, argument)) {
            if (argument == "on") { value.pacing = true; }
            else if (argument == "off") { value.pacing = false; }
            else { apps::print_option_error(option, "expected on or off"); return false; }
        } else if (option == "--destination" && next_value(argc, argv, index, option, argument)) { value.destination.address = argument;
        } else if (option == "--port" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_port(argument, value.destination.port)) { apps::print_option_error(option, "expected port 1..65535"); return false; }
        } else if (option == "--bind" && next_value(argc, argv, index, option, argument)) { value.local.address = argument; value.bind_local = true;
        } else if (option == "--bind-port" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_port(argument, value.local.port, true)) { apps::print_option_error(option, "expected port 0..65535"); return false; } value.bind_local = true;
        } else if (option == "--width" && next_value(argc, argv, index, option, argument)) {
            std::uint32_t width{0}; if (!apps::parse_u32(argument, width) || width > 65'535U) { apps::print_option_error(option, "expected width 1..65535"); return false; } value.format.width = static_cast<std::uint16_t>(width);
        } else if (option == "--height" && next_value(argc, argv, index, option, argument)) {
            std::uint32_t height{0}; if (!apps::parse_u32(argument, height) || height > 65'535U) { apps::print_option_error(option, "expected height 1..65535"); return false; } value.format.height = static_cast<std::uint16_t>(height);
        } else if (option == "--fps" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_rate(argument, value.format.frame_rate)) { apps::print_option_error(option, "expected RATE or NUM/DEN"); return false; }
        } else if (option == "--fps-num" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u32(argument, value.format.frame_rate.numerator) || value.format.frame_rate.numerator == 0) { apps::print_option_error(option, "expected positive numerator"); return false; }
        } else if (option == "--fps-den" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u32(argument, value.format.frame_rate.denominator) || value.format.frame_rate.denominator == 0) { apps::print_option_error(option, "expected positive denominator"); return false; }
        } else if (option == "--payload-type" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_payload_type(argument, value.payload_type)) { apps::print_option_error(option, "expected 0..127"); return false; }
        } else if (option == "--ssrc" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u32(argument, value.ssrc)) { apps::print_option_error(option, "expected uint32 value"); return false; }
        } else if (option == "--path-mtu" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_size(argument, value.path_mtu)) { apps::print_option_error(option, "expected byte count"); return false; }
        } else if (option == "--socket-buffer" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_size(argument, value.socket_buffer)) { apps::print_option_error(option, "expected byte count"); return false; }
        } else if (option == "--count" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.frame_count)) { apps::print_option_error(option, "expected unsigned integer"); return false; }
        } else if (option == "--pattern" && next_value(argc, argv, index, option, argument)) {
            if (argument != "position") { apps::print_option_error(option, "expected position"); return false; }
        } else if (option == "--stats-interval" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.stats_interval) || value.stats_interval == 0 ||
                value.stats_interval > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
                apps::print_option_error(option, "expected positive seconds"); return false;
            }
        } else if (option == "--sdp-out" && next_value(argc, argv, index, option, argument)) { value.sdp_output = argument;
        } else { std::cerr << "unknown or incomplete option: " << option << '\n'; return false; }
    }
    if (value.destination.address.empty() || value.destination.port == 0) { std::cerr << "--destination and --port are required\n"; return false; }
    const auto valid_format = video::validate_video_stream_format(value.format);
    if (!valid_format) { std::cerr << "invalid video format: " << error_name(valid_format.error_value().code) << '\n'; return false; }
    return true;
}

void print_stats(const udp_sender& sender, const std::uint64_t frames) {
    const auto counters = sender.counters();
    std::cout << "sender frames=" << frames << " packets=" << counters.packets
              << " bytes=" << counters.bytes << " errors=" << counters.errors << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    options value;
    if (!parse(argc, argv, value)) { return argc > 1 && std::string_view{argv[1]} == "--help" ? 0 : 2; }
    if (!value.sdp_output.empty()) {
        const auto description = sdp::generate({value.destination.port, value.payload_type, value.format});
        if (!description) { std::cerr << "cannot generate SDP: " << error_name(description.error_value().code) << '\n'; return 1; }
        std::ofstream output(value.sdp_output, std::ios::binary | std::ios::trunc);
        output << description.value();
        if (!output) { std::cerr << "cannot write SDP file: " << value.sdp_output << '\n'; return 1; }
    }
    const auto stride = video::minimum_stride_bytes(value.format);
    if (!stride) { std::cerr << "invalid frame stride\n"; return 1; }
    const auto frame_bytes = video::minimum_frame_buffer_bytes(value.format, stride.value());
    if (!frame_bytes) { std::cerr << "invalid frame bytes\n"; return 1; }
    std::vector<std::byte> frame_storage(frame_bytes.value());
    const video::frame_view mutable_frame{frame_storage, stride.value(), value.format};
    if (!video::generate_position_test_pattern(mutable_frame)) { std::cerr << "cannot generate test pattern\n"; return 1; }
    udp_sender_config sender_config;
    sender_config.destination = value.destination;
    sender_config.socket.path_mtu_bytes = value.path_mtu;
    sender_config.socket.send_buffer_bytes = value.socket_buffer;
    if (value.bind_local) { sender_config.local_endpoint = value.local; }
    udp_sender sender;
    const auto opened = sender.open(sender_config);
    if (!opened) { std::cerr << "UDP sender open failed: " << error_name(opened.error_value().code) << '\n'; return 1; }
    rtp::rfc4175_packetizer_config packetizer_config;
    packetizer_config.payload_type = value.payload_type;
    packetizer_config.ssrc = value.ssrc;
    packetizer_config.packet_size.path_mtu_bytes = value.path_mtu;
    rtp::rfc4175_packetizer packetizer;
    const auto configured = packetizer.configure(packetizer_config, value.format);
    if (!configured) { std::cerr << "packetizer configuration failed: " << error_name(configured.error_value().code) << '\n'; return 1; }
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    rtp::rfc4175_udp_sender_sink sink(sender);
    const video::const_frame_view frame{frame_storage, stride.value(), value.format};
    const auto frame_period = std::chrono::nanoseconds{static_cast<std::int64_t>((1'000'000'000ULL * value.format.frame_rate.denominator) / value.format.frame_rate.numerator)};
    auto next_frame = std::chrono::steady_clock::now();
    auto next_stats = next_frame + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
    std::uint64_t sent_frames{0};
    while (stop_requested == 0 && (value.continuous || sent_frames < value.frame_count)) {
        const auto packetized = packetizer.packetize(frame, sink);
        if (!packetized) { std::cerr << "frame send failed: " << error_name(packetized.error_value().code) << '\n'; return 1; }
        ++sent_frames;
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_stats) {
            print_stats(sender, sent_frames);
            next_stats = now + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
        }
        if (value.pacing) {
            next_frame += frame_period;
            if (next_frame > now) { std::this_thread::sleep_until(next_frame); } else { next_frame = now; }
        }
    }
    print_stats(sender, sent_frames);
    return 0;
}
