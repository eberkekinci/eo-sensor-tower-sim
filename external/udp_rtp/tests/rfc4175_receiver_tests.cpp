#include "rfc4175_receiver_tests.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <new>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include "udp_rtp/rtp/rfc4175.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"
#include "udp_rtp/rtp/rtp_header.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::tests::test_context;
using receiver_clock = udp_rtp::rtp::rfc4175_receiver::clock;

udp_rtp::video::video_stream_format make_format(
    const std::uint16_t width,
    const std::uint16_t height) {
    udp_rtp::video::video_stream_format format;
    format.width = width;
    format.height = height;
    format.frame_rate = {25, 1};
    return format;
}

std::vector<std::byte> make_frame_data(
    const udp_rtp::video::video_stream_format& format,
    const std::size_t stride_bytes) {
    std::vector<std::byte> frame(
        stride_bytes * static_cast<std::size_t>(format.height),
        std::byte{0xee});
    for (std::size_t row = 0; row < format.height; ++row) {
        for (std::size_t pgroup = 0; pgroup < format.width / 2U; ++pgroup) {
            const auto offset = row * stride_bytes + pgroup * 4U;
            const auto seed = static_cast<unsigned char>(
                (row * 29U + pgroup * 17U) & 0xffU);
            frame[offset] = std::byte{static_cast<unsigned char>(seed + 1U)};
            frame[offset + 1U] =
                std::byte{static_cast<unsigned char>(seed + 2U)};
            frame[offset + 2U] =
                std::byte{static_cast<unsigned char>(seed + 3U)};
            frame[offset + 3U] =
                std::byte{static_cast<unsigned char>(seed + 4U)};
        }
    }
    return frame;
}

class collecting_packet_sink final : public udp_rtp::rtp::packet_sink {
public:
    [[nodiscard]] udp_rtp::result<void> emit(
        const std::span<const std::byte> packet) noexcept override {
        try {
            packets.emplace_back(packet.begin(), packet.end());
            return udp_rtp::result<void>::success();
        } catch (const std::bad_alloc&) {
            return udp_rtp::result<void>::failure(
                udp_rtp::make_error(error_code::platform_error));
        }
    }

    std::vector<std::vector<std::byte>> packets;
};

struct copied_frame {
    std::vector<std::byte> bytes;
    std::vector<udp_rtp::rtp::missing_frame_region> missing_regions;
    std::size_t stride_bytes{0};
    std::uint32_t timestamp{0};
    std::uint32_t ssrc{0};
    bool complete{false};
};

class collecting_frame_sink final : public udp_rtp::rtp::frame_sink {
public:
    [[nodiscard]] udp_rtp::result<void> deliver(
        const udp_rtp::rtp::received_video_frame& frame) noexcept override {
        try {
            copied_frame copied;
            copied.bytes.assign(frame.frame.data.begin(), frame.frame.data.end());
            copied.missing_regions.assign(
                frame.missing_regions.begin(), frame.missing_regions.end());
            copied.stride_bytes = frame.frame.stride_bytes;
            copied.timestamp = frame.timestamp;
            copied.ssrc = frame.ssrc;
            copied.complete = frame.complete;
            frames.push_back(std::move(copied));
            return udp_rtp::result<void>::success();
        } catch (const std::bad_alloc&) {
            return udp_rtp::result<void>::failure(
                udp_rtp::make_error(error_code::platform_error));
        }
    }

    std::vector<copied_frame> frames;
};

class counting_frame_sink final : public udp_rtp::rtp::frame_sink {
public:
    [[nodiscard]] udp_rtp::result<void> deliver(
        const udp_rtp::rtp::received_video_frame& frame) noexcept override {
        if (frame.complete) {
            ++complete_frames;
        } else {
            ++incomplete_frames;
        }
        return udp_rtp::result<void>::success();
    }

    std::uint64_t complete_frames{0};
    std::uint64_t incomplete_frames{0};
};

udp_rtp::rtp::rfc4175_packetizer_config packetizer_config(
    const std::size_t path_mtu,
    const std::uint32_t sequence = 0,
    const std::uint32_t timestamp = 100) {
    udp_rtp::rtp::rfc4175_packetizer_config config;
    config.payload_type = 112;
    config.ssrc = 0x10203040;
    config.initial_extended_sequence_number = sequence;
    config.initial_timestamp = timestamp;
    config.packet_size.path_mtu_bytes = path_mtu;
    return config;
}

udp_rtp::rtp::rfc4175_receiver_config receiver_config(
    const udp_rtp::video::video_stream_format& format) {
    udp_rtp::rtp::rfc4175_receiver_config config;
    config.payload_type = 112;
    config.expected_ssrc = 0x10203040;
    config.format = format;
    config.reorder_window_packets = 64;
    config.max_in_progress_frames = 2;
    return config;
}

std::vector<std::vector<std::byte>> packetize_frame(
    const udp_rtp::video::video_stream_format& format,
    const std::span<const std::byte> frame,
    const std::size_t stride_bytes,
    const std::size_t path_mtu,
    const std::uint32_t sequence = 0,
    const std::uint32_t timestamp = 100) {
    udp_rtp::rtp::rfc4175_packetizer packetizer;
    collecting_packet_sink sink;
    if (!packetizer.configure(
            packetizer_config(path_mtu, sequence, timestamp), format)) {
        return {};
    }
    const udp_rtp::video::const_frame_view view{frame, stride_bytes, format};
    if (!packetizer.packetize(view, sink)) {
        return {};
    }
    return sink.packets;
}

bool active_pixels_equal(
    const std::span<const std::byte> actual,
    const std::size_t actual_stride,
    const std::span<const std::byte> expected,
    const std::size_t expected_stride,
    const udp_rtp::video::video_stream_format& format) {
    const auto row_bytes = static_cast<std::size_t>(format.width) * 2U;
    for (std::size_t row = 0; row < format.height; ++row) {
        if (!std::equal(
                actual.begin() +
                    static_cast<std::ptrdiff_t>(row * actual_stride),
                actual.begin() + static_cast<std::ptrdiff_t>(
                    row * actual_stride + row_bytes),
                expected.begin() +
                    static_cast<std::ptrdiff_t>(row * expected_stride))) {
            return false;
        }
    }
    return true;
}

std::vector<std::byte> make_packet(
    const std::span<const udp_rtp::rtp::rfc4175_scan_line_header> headers,
    const std::span<const std::byte> video_data,
    const std::uint32_t sequence,
    const std::uint32_t timestamp,
    const std::uint32_t ssrc = 0x10203040,
    const std::uint8_t payload_type = 112,
    const bool marker = false) {
    const auto header_bytes = udp_rtp::rtp::rtp_fixed_header_bytes +
        udp_rtp::rtp::rfc4175_extended_sequence_bytes +
        headers.size() * udp_rtp::rtp::rfc4175_scan_line_header_bytes;
    std::vector<std::byte> packet(header_bytes + video_data.size());
    const udp_rtp::rtp::rtp_header rtp_header{
        marker,
        payload_type,
        udp_rtp::rtp::extended_sequence_low(sequence),
        timestamp,
        ssrc};
    if (!udp_rtp::rtp::serialize_rtp_header(rtp_header, packet)) {
        return {};
    }
    const auto payload_headers =
        udp_rtp::rtp::serialize_rfc4175_payload_headers(
            udp_rtp::rtp::extended_sequence_high(sequence),
            headers,
            std::span<std::byte>{packet}.subspan(
                udp_rtp::rtp::rtp_fixed_header_bytes));
    if (!payload_headers) {
        return {};
    }
    std::copy(
        video_data.begin(),
        video_data.end(),
        packet.begin() + static_cast<std::ptrdiff_t>(
            udp_rtp::rtp::rtp_fixed_header_bytes + payload_headers.value()));
    return packet;
}

void write_u16_be(
    const std::uint16_t value,
    const std::span<std::byte> output) noexcept {
    output[0] = std::byte{static_cast<unsigned char>(value >> 8U)};
    output[1] = std::byte{static_cast<unsigned char>(value)};
}

void write_u32_be(
    const std::uint32_t value,
    const std::span<std::byte> output) noexcept {
    output[0] = std::byte{static_cast<unsigned char>(value >> 24U)};
    output[1] = std::byte{static_cast<unsigned char>(value >> 16U)};
    output[2] = std::byte{static_cast<unsigned char>(value >> 8U)};
    output[3] = std::byte{static_cast<unsigned char>(value)};
}

void update_packet_sequence_and_timestamp(
    const std::span<std::byte> packet,
    const std::uint32_t sequence,
    const std::uint32_t timestamp) noexcept {
    write_u16_be(
        udp_rtp::rtp::extended_sequence_low(sequence), packet.subspan(2, 2));
    write_u32_be(timestamp, packet.subspan(4, 4));
    write_u16_be(
        udp_rtp::rtp::extended_sequence_high(sequence),
        packet.subspan(udp_rtp::rtp::rtp_fixed_header_bytes, 2));
}

constexpr std::array<std::byte, 4> wire_a{
    std::byte{0x22}, std::byte{0x11}, std::byte{0x44}, std::byte{0x33}};
constexpr std::array<std::byte, 4> wire_b{
    std::byte{0x66}, std::byte{0x55}, std::byte{0x88}, std::byte{0x77}};
constexpr std::array<std::byte, 4> wire_conflict{
    std::byte{0xaa}, std::byte{0x99}, std::byte{0xcc}, std::byte{0xbb}};

void configuration_and_round_trip_test(test_context& context) {
    auto format = make_format(4, 3);
    format.line_numbering =
        udp_rtp::video::line_numbering_mode::explicit_first_active_line;
    format.first_active_line = 100;
    constexpr std::size_t source_stride = 12;
    const auto source = make_frame_data(format, source_stride);
    const auto packets = packetize_frame(
        format, source, source_stride, 84, 0x1234ffff, 0x55667788);
    context.expect_equal(
        packets.size(), std::size_t{1}, "test frame fits one multi-line packet");

    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_error(
        receiver.receive_packet({}, receiver_clock::time_point{}, sink)
            .error_value(),
        error_code::not_open,
        "unconfigured receiver rejects packets");

    auto config = receiver_config(format);
    config.output_stride_bytes = 16;
    context.expect_true(
        receiver.configure(config).has_value(),
        "receiver configures with a nonzero output stride");
    if (!packets.empty()) {
        const auto received = receiver.receive_packet(
            packets.front(), receiver_clock::time_point{}, sink);
        context.expect_true(received.has_value(), "valid frame packet is accepted");
    }
    context.expect_equal(
        sink.frames.size(), std::size_t{1}, "complete frame is delivered once");
    if (!sink.frames.empty()) {
        context.expect_true(sink.frames[0].complete, "round-trip frame is complete");
        context.expect_equal(
            sink.frames[0].stride_bytes,
            std::size_t{16},
            "receiver preserves configured output stride");
        context.expect_equal(
            sink.frames[0].timestamp,
            std::uint32_t{0x55667788},
            "delivery preserves RTP timestamp");
        context.expect_true(
            active_pixels_equal(
                sink.frames[0].bytes,
                sink.frames[0].stride_bytes,
                source,
                source_stride,
                format),
            "wire Cb-Y-Cr-Y is reconstructed as exact active YUYV pixels");
        context.expect_true(
            sink.frames[0].missing_regions.empty(),
            "complete frame has no missing regions");
    }
    const auto stats = receiver.statistics();
    context.expect_equal(
        stats.frames_complete, std::uint64_t{1}, "complete-frame stat increments");

    auto invalid = config;
    invalid.reorder_window_packets = 0;
    context.expect_error(
        receiver.configure(invalid).error_value(),
        error_code::invalid_argument,
        "zero reorder window is rejected");
    invalid = config;
    invalid.max_packet_bytes = 65'508;
    context.expect_error(
        receiver.configure(invalid).error_value(),
        error_code::invalid_argument,
        "packet bound above the UDP protocol maximum is rejected");
    invalid = config;
    invalid.output_stride_bytes = std::numeric_limits<std::size_t>::max();
    context.expect_error(
        receiver.configure(invalid).error_value(),
        error_code::arithmetic_overflow,
        "frame storage multiplication overflow is rejected");
}

void reconfiguration_resets_in_progress_frames_test(test_context& context) {
    const auto old_format = make_format(1280, 720);
    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_true(
        receiver.configure(receiver_config(old_format)).has_value(),
        "receiver configures for 720p30");

    const std::array<udp_rtp::rtp::rfc4175_scan_line_header, 1> old_headers{{
        {4, 0, false, 0, false}}};
    const auto old_packet = make_packet(old_headers, wire_a, 0, 100);
    const auto old_received = receiver.receive_packet(
        old_packet, receiver_clock::time_point{}, sink);
    context.expect_true(old_received.has_value(),
        "partial old-format frame is retained before reconfiguration");

    auto new_format = make_format(1920, 1080);
    new_format.frame_rate = {60'000, 1001};
    context.expect_true(
        receiver.reconfigure_stream(new_format).has_value(),
        "receiver accepts coordinated 1080p60000/1001 reconfiguration");
    context.expect_equal(
        receiver.statistics().frames_dropped,
        std::uint64_t{1},
        "reconfiguration discards the incompatible in-progress frame");
    context.expect_true(sink.frames.empty(),
        "reconfiguration does not deliver old-format partial frame data");

    constexpr std::size_t stride_bytes = 3840;
    const auto new_frame = make_frame_data(new_format, stride_bytes);
    const auto new_packets = packetize_frame(
        new_format, new_frame, stride_bytes, 9000, 1, 200);
    context.expect_true(!new_packets.empty(),
        "1080p reconfigured frame packetizes");
    bool accepted = true;
    for (std::size_t index = 0; index < new_packets.size(); ++index) {
        const auto received = receiver.receive_packet(
            new_packets[index],
            receiver_clock::time_point{} + std::chrono::milliseconds(index + 1U),
            sink);
        if (!received) {
            accepted = false;
            break;
        }
    }
    context.expect_true(accepted,
        "receiver accepts the complete frame after reconfiguration");
    context.expect_equal(sink.frames.size(), std::size_t{1},
        "only the reconfigured frame is delivered");
    if (sink.frames.size() != 1) {
        return;
    }
    context.expect_true(sink.frames[0].complete,
        "reconfigured frame is complete");
    context.expect_equal(sink.frames[0].timestamp, std::uint32_t{200},
        "reconfigured frame uses its new timestamp");
    context.expect_true(
        active_pixels_equal(
            sink.frames[0].bytes,
            sink.frames[0].stride_bytes,
            new_frame,
            stride_bytes,
            new_format),
        "reconfigured frame restores the new-format YUYV pixels");
}

void reorder_duplicate_loss_and_sequence_wrap_test(test_context& context) {
    const auto format = make_format(12, 1);
    const auto source = make_frame_data(format, 24);
    const auto packets = packetize_frame(
        format, source, 24, 52, 0xfffffffd, 900);
    context.expect_equal(
        packets.size(), std::size_t{6}, "one-pgroup MTU makes six packets");
    if (packets.size() != 6) {
        return;
    }

    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_true(
        receiver.configure(receiver_config(format)).has_value(),
        "reorder receiver configures");
    const std::array<std::size_t, 7> order{0, 2, 2, 1, 4, 3, 5};
    for (std::size_t position = 0; position < order.size(); ++position) {
        const auto outcome = receiver.receive_packet(
            packets[order[position]],
            receiver_clock::time_point{} +
                std::chrono::milliseconds(position),
            sink);
        context.expect_true(outcome.has_value(), "shuffled packet is handled");
        if (position == 2 && outcome) {
            context.expect_equal(
                outcome.value(),
                udp_rtp::rtp::packet_disposition::duplicate,
                "exact duplicate sequence is recognized");
        }
    }
    context.expect_equal(
        sink.frames.size(), std::size_t{1}, "shuffled frame completes once");
    if (!sink.frames.empty()) {
        context.expect_true(
            active_pixels_equal(
                sink.frames[0].bytes, 24, source, 24, format),
            "out-of-order packets reconstruct exact pixels");
    }
    const auto stats = receiver.statistics();
    context.expect_equal(
        stats.duplicate_packets, std::uint64_t{1}, "duplicate packet is counted");
    context.expect_true(
        stats.reordered_packets >= 2, "late packets are counted as reordered");
    context.expect_equal(
        stats.lost_packets,
        std::uint64_t{0},
        "provisional gaps are cleared when late packets arrive");
}

void long_run_sequence_and_timestamp_test(test_context& context) {
    constexpr std::uint64_t packet_count = 100'000;
    constexpr std::uint32_t initial_sequence = 0xffff0000U;
    constexpr std::uint32_t initial_timestamp = 0xfffffff0U;
    constexpr std::uint32_t timestamp_step = 3003U;
    const auto format = make_format(2, 1);
    constexpr std::array header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    auto packet = make_packet(
        header, wire_a, initial_sequence, initial_timestamp, 0x10203040, 112, true);

    udp_rtp::rtp::rfc4175_receiver receiver;
    counting_frame_sink sink;
    context.expect_true(
        receiver.configure(receiver_config(format)).has_value(),
        "long-run receiver configures");
    if (packet.empty()) {
        context.expect_true(false, "long-run packet fixture serializes");
        return;
    }

    bool accepted = true;
    for (std::uint64_t index = 0; index < packet_count; ++index) {
        const auto sequence = initial_sequence +
            static_cast<std::uint32_t>(index);
        const auto timestamp = initial_timestamp + static_cast<std::uint32_t>(
            index * static_cast<std::uint64_t>(timestamp_step));
        update_packet_sequence_and_timestamp(packet, sequence, timestamp);
        const auto received = receiver.receive_packet(
            packet,
            receiver_clock::time_point{} +
                std::chrono::microseconds(static_cast<std::int64_t>(index)),
            sink);
        if (!received ||
            received.value() != udp_rtp::rtp::packet_disposition::accepted) {
            accepted = false;
            break;
        }
    }
    context.expect_true(
        accepted,
        "long-run sequence and timestamp wrap packets are accepted");
    context.expect_equal(
        sink.complete_frames,
        packet_count,
        "long-run packets each retire one complete frame");
    context.expect_equal(
        sink.incomplete_frames,
        std::uint64_t{0},
        "long-run packets do not produce incomplete frames");
    const auto stats = receiver.statistics();
    context.expect_equal(
        stats.lost_packets,
        std::uint64_t{0},
        "long-run serial wrap does not invent packet loss");
    context.expect_equal(
        stats.reordered_packets,
        std::uint64_t{0},
        "long-run serial wrap does not invent reordering");

    const auto ambiguous_sequence = initial_sequence +
        static_cast<std::uint32_t>(packet_count) + 0x80000000U;
    update_packet_sequence_and_timestamp(
        packet,
        ambiguous_sequence,
        initial_timestamp + static_cast<std::uint32_t>(
            packet_count * static_cast<std::uint64_t>(timestamp_step)));
    const auto ambiguous = receiver.receive_packet(
        packet,
        receiver_clock::time_point{} + std::chrono::seconds{1},
        sink);
    context.expect_true(ambiguous.has_value(),
        "half-range serial ambiguity is handled without a parser error");
    if (ambiguous) {
        context.expect_equal(
            ambiguous.value(), udp_rtp::rtp::packet_disposition::stale,
            "half-range serial ambiguity is rejected as stale");
    }
}

void incomplete_timeout_and_bounded_frames_test(test_context& context) {
    const auto format = make_format(8, 2);
    constexpr std::array one_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    const auto partial_a = make_packet(one_header, wire_a, 10, 100);
    const auto partial_b = make_packet(one_header, wire_b, 11, 200);
    const auto start = receiver_clock::time_point{};

    auto delivery_config = receiver_config(format);
    delivery_config.max_in_progress_frames = 1;
    delivery_config.incomplete_frame_timeout = std::chrono::milliseconds(10);
    delivery_config.incomplete_policy =
        udp_rtp::rtp::incomplete_frame_policy::deliver_with_missing_regions;
    udp_rtp::rtp::rfc4175_receiver delivery_receiver;
    collecting_frame_sink delivery_sink;
    context.expect_true(
        delivery_receiver.configure(delivery_config).has_value(),
        "incomplete-delivery receiver configures");
    context.expect_true(
        delivery_receiver.receive_packet(partial_a, start, delivery_sink)
            .has_value(),
        "partial frame is retained");
    context.expect_true(
        delivery_receiver.expire_frames(
            start + std::chrono::milliseconds(10), delivery_sink).has_value(),
        "timeout expires an incomplete frame");
    context.expect_equal(
        delivery_sink.frames.size(),
        std::size_t{1},
        "incomplete delivery policy emits the expired frame");
    if (!delivery_sink.frames.empty()) {
        const auto& frame = delivery_sink.frames.front();
        context.expect_true(!frame.complete, "expired frame is marked incomplete");
        context.expect_equal(
            frame.missing_regions.size(),
            std::size_t{2},
            "missing pgroups collapse into one region per affected row");
        if (frame.missing_regions.size() == 2) {
            context.expect_equal(
                frame.missing_regions[0].row,
                std::uint16_t{0},
                "first missing region is on row zero");
            context.expect_equal(
                frame.missing_regions[0].pixel_offset,
                std::uint16_t{2},
                "first missing region starts after received pgroup");
            context.expect_equal(
                frame.missing_regions[0].pixel_count,
                std::uint16_t{6},
                "first missing region spans remaining row pixels");
            context.expect_equal(
                frame.missing_regions[1].pixel_count,
                std::uint16_t{8},
                "second missing region spans the untouched row");
        }
    }

    auto discard_config = delivery_config;
    discard_config.incomplete_policy =
        udp_rtp::rtp::incomplete_frame_policy::discard;
    udp_rtp::rtp::rfc4175_receiver discard_receiver;
    collecting_frame_sink discard_sink;
    context.expect_true(
        discard_receiver.configure(discard_config).has_value(),
        "discard-policy receiver configures");
    static_cast<void>(discard_receiver.receive_packet(partial_a, start, discard_sink));
    context.expect_true(
        discard_receiver.expire_frames(
            start + std::chrono::milliseconds(11), discard_sink).has_value(),
        "discard policy expires safely");
    context.expect_true(
        discard_sink.frames.empty(), "discard policy emits no incomplete frame");
    context.expect_equal(
        discard_receiver.statistics().frames_dropped,
        std::uint64_t{1},
        "discarded incomplete frame is counted");

    auto bounded_config = delivery_config;
    bounded_config.incomplete_frame_timeout = std::chrono::milliseconds(100);
    udp_rtp::rtp::rfc4175_receiver bounded_receiver;
    collecting_frame_sink bounded_sink;
    context.expect_true(
        bounded_receiver.configure(bounded_config).has_value(),
        "bounded receiver configures");
    static_cast<void>(bounded_receiver.receive_packet(partial_a, start, bounded_sink));
    context.expect_true(
        bounded_receiver.receive_packet(
            partial_b, start + std::chrono::milliseconds(1), bounded_sink)
            .has_value(),
        "new timestamp evicts the sole retained frame");
    context.expect_equal(
        bounded_receiver.statistics().frames_evicted,
        std::uint64_t{1},
        "bounded pool records one eviction");
    context.expect_equal(
        bounded_sink.frames.size(),
        std::size_t{1},
        "evicted incomplete frame follows configured delivery policy");
}

void malformed_packet_and_bounds_test(test_context& context) {
    const auto format = make_format(4, 2);
    auto config = receiver_config(format);
    config.max_packet_bytes = 64;
    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_true(receiver.configure(config).has_value(), "bounds receiver configures");

    auto expect_malformed = [&](const std::span<const std::byte> packet,
                                const char* description) {
        const auto received = receiver.receive_packet(
            packet, receiver_clock::time_point{}, sink);
        context.expect_error(
            received.error_value(), error_code::malformed_packet, description);
    };

    constexpr std::array<std::byte, 11> short_rtp{};
    expect_malformed(short_rtp, "packet shorter than RTP header is rejected");

    constexpr std::array valid_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    auto valid = make_packet(valid_header, wire_a, 1, 100);
    auto invalid_version = valid;
    invalid_version[0] = std::byte{0x40};
    expect_malformed(invalid_version, "illegal RTP version is rejected");

    auto continuation = valid;
    continuation[udp_rtp::rtp::rtp_fixed_header_bytes + 6U] |= std::byte{0x80};
    expect_malformed(continuation, "unterminated continuation chain is rejected");

    auto excessive_length = valid;
    excessive_length[udp_rtp::rtp::rtp_fixed_header_bytes + 2U] = std::byte{0};
    excessive_length[udp_rtp::rtp::rtp_fixed_header_bytes + 3U] = std::byte{8};
    expect_malformed(excessive_length, "declared line data beyond packet is rejected");

    constexpr std::array invalid_line{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 2, false, 0, false}};
    expect_malformed(
        make_packet(invalid_line, wire_a, 1, 100),
        "line outside configured raster is rejected");
    constexpr std::array invalid_offset{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 4, false}};
    expect_malformed(
        make_packet(invalid_offset, wire_a, 1, 100),
        "offset at configured width is rejected");
    constexpr std::array odd_offset{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 1, false}};
    expect_malformed(
        make_packet(odd_offset, wire_a, 1, 100),
        "odd pixel offset violates pgroup alignment");
    constexpr std::array interlaced_field{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, true, 0, false}};
    expect_malformed(
        make_packet(interlaced_field, wire_a, 1, 100),
        "field-identification bit is rejected for progressive video");
    constexpr std::array short_wire{std::byte{1}, std::byte{2}};
    constexpr std::array non_pgroup{
        udp_rtp::rtp::rfc4175_scan_line_header{2, 0, false, 0, false}};
    expect_malformed(
        make_packet(non_pgroup, short_wire, 1, 100),
        "non-pgroup fragment length is rejected");

    constexpr std::array<std::byte, 8> eight_wire{
        std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4},
        std::byte{5}, std::byte{6}, std::byte{7}, std::byte{8}};
    constexpr std::array write_past_row{
        udp_rtp::rtp::rfc4175_scan_line_header{8, 0, false, 2, false}};
    expect_malformed(
        make_packet(write_past_row, eight_wire, 1, 100),
        "fragment that would write beyond a row is rejected");

    constexpr std::array overlapping_headers{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, true},
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    expect_malformed(
        make_packet(overlapping_headers, eight_wire, 1, 100),
        "overlapping fragments inside one packet are rejected");

    std::vector<std::byte> oversized(65, std::byte{0});
    expect_malformed(
        oversized, "packet above configured bound is rejected before parsing");
    context.expect_true(
        sink.frames.empty(), "malformed cases never deliver or overrun a frame");
    context.expect_true(
        receiver.statistics().malformed_packets >= 10,
        "all malformed cases contribute to receiver statistics");
}

void deterministic_malformed_packet_torture_test(test_context& context) {
    const auto format = make_format(2, 1);
    auto config = receiver_config(format);
    config.max_packet_bytes = 64;
    udp_rtp::rtp::rfc4175_receiver receiver;
    counting_frame_sink sink;
    context.expect_true(
        receiver.configure(config).has_value(),
        "malformed-packet torture receiver configures");

    std::uint64_t rejected = 0;
    for (std::size_t size = 0; size < udp_rtp::rtp::rtp_fixed_header_bytes;
         ++size) {
        std::array<std::byte, udp_rtp::rtp::rtp_fixed_header_bytes> packet{};
        const auto received = receiver.receive_packet(
            std::span<const std::byte>{packet}.first(size),
            receiver_clock::time_point{}, sink);
        context.expect_error(
            received.error_value(), error_code::malformed_packet,
            "all truncated RTP fixed headers are rejected");
        ++rejected;
    }

    std::uint32_t generator_state = 0x6d2b79f5U;
    for (std::uint32_t index = 0; index < 256U; ++index) {
        std::array<std::byte, 20> packet{};
        for (auto& value : packet) {
            generator_state = generator_state * 1'664'525U + 1'013'904'223U;
            value = std::byte{static_cast<unsigned char>(generator_state >> 24U)};
        }
        packet[0] = std::byte{0x80};
        packet[1] = std::byte{112};
        write_u16_be(static_cast<std::uint16_t>(index),
                     std::span<std::byte>{packet}.subspan(2, 2));
        write_u32_be(index, std::span<std::byte>{packet}.subspan(4, 4));
        write_u32_be(0x10203040U, std::span<std::byte>{packet}.subspan(8, 4));
        // The packet contains a valid RTP header and a declared four-byte
        // pgroup, but deliberately omits the declared video bytes.
        packet[14] = std::byte{0x00};
        packet[15] = std::byte{0x04};
        packet[16] = std::byte{0x00};
        packet[17] = std::byte{0x00};
        packet[18] = std::byte{0x00};
        packet[19] = std::byte{0x00};
        const auto received = receiver.receive_packet(
            packet, receiver_clock::time_point{}, sink);
        context.expect_error(
            received.error_value(), error_code::malformed_packet,
            "deterministic hostile payload is rejected before frame mutation");
        ++rejected;
    }

    context.expect_equal(
        receiver.statistics().malformed_packets,
        rejected,
        "every deterministic hostile packet increments malformed statistics");
    context.expect_equal(
        sink.complete_frames,
        std::uint64_t{0},
        "hostile packets never deliver a frame");
}

void overlap_filtering_and_stale_test(test_context& context) {
    const auto format = make_format(4, 1);
    constexpr std::array first_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    constexpr std::array second_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 2, false}};
    const auto first = make_packet(first_header, wire_a, 10, 100);

    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_true(
        receiver.configure(receiver_config(format)).has_value(),
        "overlap receiver configures");
    context.expect_error(
        receiver.receive_packet(
            make_packet(first_header, wire_a, 10, 100, 0x10203040, 111),
            receiver_clock::time_point{}, sink).error_value(),
        error_code::unexpected_payload_type,
        "unexpected payload type is rejected");
    context.expect_error(
        receiver.receive_packet(
            make_packet(first_header, wire_a, 10, 100, 0x55667788),
            receiver_clock::time_point{}, sink).error_value(),
        error_code::unexpected_ssrc,
        "unexpected configured SSRC is rejected");
    context.expect_true(
        receiver.receive_packet(first, receiver_clock::time_point{}, sink)
            .has_value(),
        "first fragment is accepted");
    context.expect_error(
        receiver.receive_packet(
            make_packet(first_header, wire_conflict, 10, 100),
            receiver_clock::time_point{}, sink).error_value(),
        error_code::malformed_packet,
        "reused sequence with different packet bytes is rejected");
    context.expect_true(
        receiver.receive_packet(
            make_packet(first_header, wire_a, 11, 100),
            receiver_clock::time_point{}, sink).has_value(),
        "same fragment under a new sequence is accepted as duplicate data");
    context.expect_error(
        receiver.receive_packet(
            make_packet(first_header, wire_conflict, 12, 100),
            receiver_clock::time_point{}, sink).error_value(),
        error_code::malformed_packet,
        "conflicting overlap is rejected before mutating the frame");
    context.expect_true(
        receiver.receive_packet(
            make_packet(second_header, wire_b, 13, 100, 0x10203040, 112, true),
            receiver_clock::time_point{}, sink).has_value(),
        "nonoverlapping tail completes the frame");
    context.expect_equal(
        sink.frames.size(), std::size_t{1}, "overlap test frame completes once");
    if (!sink.frames.empty()) {
        constexpr std::array expected_yuyv{
            std::byte{0x11}, std::byte{0x22}, std::byte{0x33}, std::byte{0x44},
            std::byte{0x55}, std::byte{0x66}, std::byte{0x77}, std::byte{0x88}};
        context.expect_bytes_equal(
            sink.frames[0].bytes, expected_yuyv,
            "conflicting fragment did not corrupt reconstructed YUYV");
    }
    const auto stale = receiver.receive_packet(
        make_packet(first_header, wire_a, 14, 100),
        receiver_clock::time_point{}, sink);
    context.expect_true(stale.has_value(), "retired timestamp is handled safely");
    if (stale) {
        context.expect_equal(
            stale.value(),
            udp_rtp::rtp::packet_disposition::stale,
            "packet for retired timestamp is classified stale");
    }
    const auto stats = receiver.statistics();
    context.expect_equal(
        stats.duplicate_fragments,
        std::uint64_t{1},
        "exact overlapping pgroup is counted as a duplicate fragment");
    context.expect_equal(
        stats.unexpected_payload_type_packets,
        std::uint64_t{1},
        "payload-type rejection is counted");
    context.expect_equal(
        stats.unexpected_ssrc_packets,
        std::uint64_t{1},
        "SSRC rejection is counted");

    auto learned_config = receiver_config(format);
    learned_config.expected_ssrc.reset();
    udp_rtp::rtp::rfc4175_receiver learned_receiver;
    collecting_frame_sink learned_sink;
    context.expect_true(
        learned_receiver.configure(learned_config).has_value(),
        "learned-SSRC receiver configures");
    static_cast<void>(learned_receiver.receive_packet(
        first, receiver_clock::time_point{}, learned_sink));
    context.expect_error(
        learned_receiver.receive_packet(
            make_packet(second_header, wire_b, 11, 100, 0x55667788),
            receiver_clock::time_point{}, learned_sink).error_value(),
        error_code::unexpected_ssrc,
        "unset SSRC learns first source and prevents stream mixing");
}

void interleaved_frames_and_timestamp_wrap_test(test_context& context) {
    const auto format = make_format(4, 1);
    constexpr std::array first_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 0, false}};
    constexpr std::array second_header{
        udp_rtp::rtp::rfc4175_scan_line_header{4, 0, false, 2, false}};
    udp_rtp::rtp::rfc4175_receiver receiver;
    collecting_frame_sink sink;
    context.expect_true(
        receiver.configure(receiver_config(format)).has_value(),
        "interleaving receiver configures");

    const std::array packets{
        make_packet(first_header, wire_a, 100, 0xfffffff0),
        make_packet(first_header, wire_conflict, 101, 0x00000020),
        make_packet(second_header, wire_b, 103, 0x00000020),
        make_packet(second_header, wire_b, 102, 0xfffffff0)};
    for (std::size_t index = 0; index < packets.size(); ++index) {
        context.expect_true(
            receiver.receive_packet(
                packets[index],
                receiver_clock::time_point{} + std::chrono::milliseconds(index),
                sink).has_value(),
            "interleaved packet is accepted");
    }
    context.expect_equal(
        sink.frames.size(), std::size_t{2}, "both interleaved frames complete");
    if (sink.frames.size() == 2) {
        context.expect_equal(
            sink.frames[0].timestamp,
            std::uint32_t{0x00000020},
            "post-wrap timestamp may complete first");
        context.expect_equal(
            sink.frames[1].timestamp,
            std::uint32_t{0xfffffff0},
            "already-active pre-wrap frame may complete later");
    }
    const auto stats = receiver.statistics();
    context.expect_equal(
        stats.frames_complete, std::uint64_t{2}, "both frames are counted complete");
    context.expect_equal(
        stats.lost_packets,
        std::uint64_t{0},
        "late interleaved sequence clears the observed gap");
}

class forwarding_packet_sink final : public udp_rtp::rtp::packet_sink {
public:
    forwarding_packet_sink(
        udp_rtp::rtp::rfc4175_receiver& receiver,
        collecting_frame_sink& sink) noexcept
        : receiver_(receiver), sink_(sink) {}

    [[nodiscard]] udp_rtp::result<void> emit(
        const std::span<const std::byte> packet) noexcept override {
        const auto received = receiver_.receive_packet(packet, now_, sink_);
        now_ += std::chrono::microseconds(1);
        if (!received) {
            return udp_rtp::result<void>::failure(received.error_value());
        }
        return udp_rtp::result<void>::success();
    }

private:
    udp_rtp::rtp::rfc4175_receiver& receiver_;
    collecting_frame_sink& sink_;
    receiver_clock::time_point now_{};
};

void practical_frame_smoke_test(test_context& context) {
    for (const auto& dimensions :
         {std::pair<std::uint16_t, std::uint16_t>{1280, 720},
          std::pair<std::uint16_t, std::uint16_t>{1920, 1080}}) {
        const auto format = make_format(dimensions.first, dimensions.second);
        const auto stride = static_cast<std::size_t>(format.width) * 2U;
        const auto source = make_frame_data(format, stride);
        udp_rtp::rtp::rfc4175_receiver receiver;
        collecting_frame_sink frame_sink;
        context.expect_true(
            receiver.configure(receiver_config(format)).has_value(),
            "practical-size receiver configures");
        forwarding_packet_sink forwarding(receiver, frame_sink);
        udp_rtp::rtp::rfc4175_packetizer packetizer;
        context.expect_true(
            packetizer.configure(packetizer_config(9000), format).has_value(),
            "practical-size jumbo packetizer configures");
        const udp_rtp::video::const_frame_view view{source, stride, format};
        context.expect_true(
            packetizer.packetize(view, forwarding).has_value(),
            "practical-size frame packetizes directly into receiver");
        context.expect_equal(
            frame_sink.frames.size(),
            std::size_t{1},
            "practical-size frame is delivered once");
        if (!frame_sink.frames.empty()) {
            context.expect_bytes_equal(
                frame_sink.frames[0].bytes,
                source,
                "720p/1080p smoke frame reconstructs byte for byte");
        }
    }
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> rfc4175_receiver_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{
            "RFC 4175 receiver configuration and round trip",
            configuration_and_round_trip_test},
        test_case{
            "RFC 4175 receiver stream reconfiguration",
            reconfiguration_resets_in_progress_frames_test},
        test_case{
            "RFC 4175 receiver reorder duplicate loss and sequence wrap",
            reorder_duplicate_loss_and_sequence_wrap_test},
        test_case{
            "RFC 4175 receiver long-run sequence and timestamp wrap",
            long_run_sequence_and_timestamp_test},
        test_case{
            "RFC 4175 receiver incomplete timeout and bounded frames",
            incomplete_timeout_and_bounded_frames_test},
        test_case{
            "RFC 4175 receiver malformed packets and bounds",
            malformed_packet_and_bounds_test},
        test_case{
            "RFC 4175 receiver deterministic malformed-packet torture",
            deterministic_malformed_packet_torture_test},
        test_case{
            "RFC 4175 receiver overlap filtering and stale timestamps",
            overlap_filtering_and_stale_test},
        test_case{
            "RFC 4175 receiver interleaved frames and timestamp wrap",
            interleaved_frames_and_timestamp_wrap_test},
        test_case{
            "RFC 4175 receiver practical frame smoke",
            practical_frame_smoke_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
