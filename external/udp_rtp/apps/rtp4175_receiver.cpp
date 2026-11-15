#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "rtp4175_cli_support.hpp"

#include "udp_rtp/common/error.hpp"
#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"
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
    endpoint local{address_family::ipv4, "0.0.0.0", 0};
    video::video_stream_format format{default_format()};
    std::size_t socket_buffer{0};
    std::size_t reorder_window{256};
    std::uint64_t incomplete_timeout_ms{100};
    std::uint64_t frame_count{0};
    std::uint64_t duration_seconds{0};
    std::uint64_t stats_interval{1};
    std::uint8_t payload_type{96};
    std::string sdp_input;
    std::string raw_output;
    bool use_sdp{false};
    bool verify_pattern{false};
    rtp::incomplete_frame_policy incomplete_policy{rtp::incomplete_frame_policy::discard};
};

class output_sink final : public rtp::frame_sink {
public:
    output_sink(const bool verify_pattern, const std::string& raw_output)
        : verify_pattern_(verify_pattern), output_requested_(!raw_output.empty()) {
        if (output_requested_) { output_.open(raw_output, std::ios::binary | std::ios::trunc); }
    }
    [[nodiscard]] bool output_is_usable() const noexcept { return !output_requested_ || static_cast<bool>(output_); }
    [[nodiscard]] result<void> deliver(const rtp::received_video_frame& frame) noexcept override {
        ++frames;
        if (!frame.complete) { ++incomplete_frames; }
        if (verify_pattern_) {
            const auto verified = video::verify_position_test_pattern(frame.frame);
            if (!verified) { return result<void>::failure(verified.error_value()); }
            if (!frame.complete || !verified.value()) { ++verification_failures; }
        }
        if (output_.is_open()) {
            output_.write(reinterpret_cast<const char*>(frame.frame.data.data()), static_cast<std::streamsize>(frame.frame.data.size()));
            if (!output_) { return result<void>::failure(make_error(error_code::platform_error)); }
        }
        return result<void>::success();
    }
    std::uint64_t frames{0};
    std::uint64_t incomplete_frames{0};
    std::uint64_t verification_failures{0};
private:
    bool verify_pattern_{false};
    bool output_requested_{false};
    std::ofstream output_;
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " --port PORT (--sdp-in FILE | format options) [options]\n\n"
        << "Receive RFC 4175 RTP-over-UDP and reconstruct YUYV frames.\n\n"
        << "Options:\n"
        << "  --port PORT              Required local port unless supplied by SDP\n"
        << "  --bind IPV4              Local IPv4 address (default: 0.0.0.0)\n"
        << "  --sdp-in FILE            Matching RFC 4175 SDP configuration\n"
        << "  --width PIXELS --height PIXELS --fps RATE  Explicit format (defaults: 640x480, 30/1)\n"
        << "  --fps-num N --fps-den N  Equivalent explicit rational-rate form\n"
        << "  --payload-type PT        RTP payload type 0..127 (default: 96)\n"
        << "  --reorder-window N       Extended RTP packet window (default: 256)\n"
        << "  --incomplete-timeout-ms N  Incomplete-frame timeout (default: 100)\n"
        << "  --incomplete-policy discard|deliver  Timeout policy (default: discard)\n"
        << "  --raw-out FILE           Write reconstructed YUYV frames to FILE\n"
        << "  --verify-pattern         Verify the sender's deterministic position pattern\n"
        << "  --socket-buffer BYTES    Set SO_RCVBUF\n"
        << "  --count N                Stop after N delivered frames; 0 is continuous\n"
        << "  --duration SECONDS       Stop after this duration\n"
        << "  --stats-interval SECONDS Periodic stats interval (default: 1)\n"
        << "  --help                   Show this help\n";
}

bool next_value(int argc, char* argv[], int& index, const std::string_view option, std::string_view& value) {
    if (++index >= argc) { std::cerr << "missing value for " << option << '\n'; return false; }
    value = argv[index]; return true;
}

bool parse(int argc, char* argv[], options& value) {
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]}; std::string_view argument;
        if (option == "--help") { usage(argv[0]); return false; }
        if (option == "--verify-pattern") { value.verify_pattern = true;
        } else if (option == "--port" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_port(argument, value.local.port)) { apps::print_option_error(option, "expected port 1..65535"); return false; }
        } else if (option == "--bind" && next_value(argc, argv, index, option, argument)) { value.local.address = argument;
        } else if (option == "--sdp-in" && next_value(argc, argv, index, option, argument)) { value.sdp_input = argument; value.use_sdp = true;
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
        } else if (option == "--reorder-window" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_size(argument, value.reorder_window)) { apps::print_option_error(option, "expected packet count"); return false; }
        } else if (option == "--incomplete-timeout-ms" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.incomplete_timeout_ms) || value.incomplete_timeout_ms == 0 ||
                value.incomplete_timeout_ms > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) { apps::print_option_error(option, "expected positive milliseconds"); return false; }
        } else if (option == "--incomplete-policy" && next_value(argc, argv, index, option, argument)) {
            if (argument == "discard") { value.incomplete_policy = rtp::incomplete_frame_policy::discard; }
            else if (argument == "deliver") { value.incomplete_policy = rtp::incomplete_frame_policy::deliver_with_missing_regions; }
            else { apps::print_option_error(option, "expected discard or deliver"); return false; }
        } else if (option == "--raw-out" && next_value(argc, argv, index, option, argument)) { value.raw_output = argument;
        } else if (option == "--socket-buffer" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_size(argument, value.socket_buffer)) { apps::print_option_error(option, "expected byte count"); return false; }
        } else if (option == "--count" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.frame_count)) { apps::print_option_error(option, "expected unsigned integer"); return false; }
        } else if (option == "--duration" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.duration_seconds) || value.duration_seconds == 0 ||
                value.duration_seconds > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) { apps::print_option_error(option, "expected positive seconds"); return false; }
        } else if (option == "--stats-interval" && next_value(argc, argv, index, option, argument)) {
            if (!apps::parse_u64(argument, value.stats_interval) || value.stats_interval == 0 ||
                value.stats_interval > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) { apps::print_option_error(option, "expected positive seconds"); return false; }
        } else { std::cerr << "unknown or incomplete option: " << option << '\n'; return false; }
    }
    if (value.use_sdp) {
        std::ifstream input(value.sdp_input, std::ios::binary);
        const std::string text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
        const auto parsed = sdp::parse(text);
        if (!input || !parsed) { std::cerr << "cannot parse SDP file\n"; return false; }
        value.local.port = parsed.value().media_port; value.payload_type = parsed.value().payload_type; value.format = parsed.value().format;
    }
    if (value.local.port == 0) { std::cerr << "--port or --sdp-in is required\n"; return false; }
    const auto valid_format = video::validate_video_stream_format(value.format);
    if (!valid_format) { std::cerr << "invalid video format: " << error_name(valid_format.error_value().code) << '\n'; return false; }
    return true;
}

void print_stats(const udp_receiver& udp_receiver, const rtp::rfc4175_receiver& receiver,
                 const output_sink& sink) {
    const auto udp = udp_receiver.counters();
    const auto rtp_stats = receiver.statistics();
    std::cout << "receiver frames=" << sink.frames << " incomplete=" << sink.incomplete_frames
              << " verification_failures=" << sink.verification_failures
              << " udp_packets=" << udp.packets << " udp_errors=" << udp.errors
              << " accepted=" << rtp_stats.packets_accepted
              << " malformed=" << rtp_stats.malformed_packets
              << " duplicate=" << rtp_stats.duplicate_packets
              << " reordered=" << rtp_stats.reordered_packets
              << " lost=" << rtp_stats.lost_packets
              << " expired=" << rtp_stats.frames_expired << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    options value;
    if (!parse(argc, argv, value)) { return argc > 1 && std::string_view{argv[1]} == "--help" ? 0 : 2; }
    output_sink sink(value.verify_pattern, value.raw_output);
    if (!sink.output_is_usable()) { std::cerr << "cannot open raw output file\n"; return 1; }
    rtp::rfc4175_receiver_config receiver_config;
    receiver_config.payload_type = value.payload_type; receiver_config.format = value.format;
    receiver_config.reorder_window_packets = value.reorder_window;
    receiver_config.incomplete_frame_timeout = std::chrono::milliseconds{static_cast<std::int64_t>(value.incomplete_timeout_ms)};
    receiver_config.incomplete_policy = value.incomplete_policy;
    rtp::rfc4175_receiver receiver;
    const auto configured = receiver.configure(receiver_config);
    if (!configured) { std::cerr << "RTP receiver configuration failed: " << error_name(configured.error_value().code) << '\n'; return 1; }
    udp_receiver_config udp_config;
    udp_config.local_endpoint = value.local; udp_config.socket.receive_buffer_bytes = value.socket_buffer;
    udp_config.socket.receive_wait = {wait_mode::timeout, std::chrono::milliseconds{100}};
    udp_receiver udp_receiver;
    const auto opened = udp_receiver.open(udp_config);
    if (!opened) { std::cerr << "UDP receiver open failed: " << error_name(opened.error_value().code) << '\n'; return 1; }
    std::vector<std::byte> packet_buffer(65'507);
    std::signal(SIGINT, request_stop); std::signal(SIGTERM, request_stop);
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = value.duration_seconds == 0 ? std::chrono::steady_clock::time_point::max() : started + std::chrono::seconds{static_cast<std::int64_t>(value.duration_seconds)};
    auto next_stats = started + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
    while (stop_requested == 0 && (value.frame_count == 0 || sink.frames < value.frame_count) && std::chrono::steady_clock::now() < deadline) {
        const auto received = rtp::receive_rfc4175_udp_packet(udp_receiver, packet_buffer, receiver, sink);
        if (!received && received.error_value().code != error_code::timeout) { std::cerr << "receive failed: " << error_name(received.error_value().code) << '\n'; return 1; }
        const auto expired = rtp::expire_rfc4175_udp_frames(receiver, sink);
        if (!expired) { std::cerr << "frame expiration failed: " << error_name(expired.error_value().code) << '\n'; return 1; }
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_stats) {
            print_stats(udp_receiver, receiver, sink);
            next_stats = now + std::chrono::seconds{static_cast<std::int64_t>(value.stats_interval)};
        }
    }
    print_stats(udp_receiver, receiver, sink);
    return sink.verification_failures == 0 ? 0 : 1;
}
