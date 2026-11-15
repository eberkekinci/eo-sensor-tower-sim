#include "rfc4175_packetizer_tests.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <new>
#include <span>
#include <vector>

#include "udp_rtp/rtp/rfc4175.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rtp_header.hpp"

namespace {

using udp_rtp::error_code;
using udp_rtp::tests::test_context;

udp_rtp::video::video_stream_format make_format(
    const std::uint16_t width,
    const std::uint16_t height,
    const std::uint32_t rate_numerator = 25,
    const std::uint32_t rate_denominator = 1) {
    udp_rtp::video::video_stream_format format;
    format.width = width;
    format.height = height;
    format.frame_rate = {rate_numerator, rate_denominator};
    return format;
}

std::vector<std::byte> make_frame_data(
    const udp_rtp::video::video_stream_format& format,
    const std::size_t stride_bytes) {
    std::vector<std::byte> data(
        stride_bytes * static_cast<std::size_t>(format.height),
        std::byte{0xee});
    for (std::size_t row = 0; row < format.height; ++row) {
        for (std::size_t pgroup = 0; pgroup < format.width / 2U; ++pgroup) {
            const auto offset = row * stride_bytes + pgroup * 4U;
            const auto seed = static_cast<unsigned char>(
                (row * 37U + pgroup * 11U) & 0xffU);
            data[offset] = std::byte{static_cast<unsigned char>(seed + 1U)};
            data[offset + 1U] =
                std::byte{static_cast<unsigned char>(seed + 2U)};
            data[offset + 2U] =
                std::byte{static_cast<unsigned char>(seed + 3U)};
            data[offset + 3U] =
                std::byte{static_cast<unsigned char>(seed + 4U)};
        }
    }
    return data;
}

std::vector<std::byte> tight_active_frame(
    const std::span<const std::byte> frame,
    const udp_rtp::video::video_stream_format& format,
    const std::size_t stride_bytes) {
    const auto row_bytes = static_cast<std::size_t>(format.width) * 2U;
    std::vector<std::byte> active(
        row_bytes * static_cast<std::size_t>(format.height));
    for (std::size_t row = 0; row < format.height; ++row) {
        const auto source = frame.subspan(row * stride_bytes, row_bytes);
        std::copy(source.begin(), source.end(), active.begin() +
            static_cast<std::ptrdiff_t>(row * row_bytes));
    }
    return active;
}

udp_rtp::rtp::rfc4175_packetizer_config make_config(
    const std::size_t path_mtu_bytes) {
    udp_rtp::rtp::rfc4175_packetizer_config config;
    config.payload_type = 112;
    config.ssrc = 0x10203040;
    config.packet_size.path_mtu_bytes = path_mtu_bytes;
    return config;
}

class collecting_sink final : public udp_rtp::rtp::packet_sink {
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

class reconfiguring_sink final : public udp_rtp::rtp::packet_sink {
public:
    reconfiguring_sink(
        udp_rtp::rtp::rfc4175_packetizer& packetizer,
        const udp_rtp::video::video_stream_format& format) noexcept
        : packetizer_(packetizer), format_(format) {}

    [[nodiscard]] udp_rtp::result<void> emit(
        const std::span<const std::byte>) noexcept override {
        called = true;
        reconfigure_error = packetizer_.reconfigure_stream(format_).error_value();
        return udp_rtp::result<void>::success();
    }

    bool called{false};
    udp_rtp::error reconfigure_error{};

private:
    udp_rtp::rtp::rfc4175_packetizer& packetizer_;
    udp_rtp::video::video_stream_format format_;
};

bool reconstruct_packets(
    const std::span<const std::vector<std::byte>> packets,
    const udp_rtp::video::video_stream_format& format,
    std::vector<std::byte>& reconstructed) {
    constexpr std::size_t max_test_lines = 8;
    const auto row_bytes = static_cast<std::size_t>(format.width) * 2U;
    reconstructed.assign(
        row_bytes * static_cast<std::size_t>(format.height),
        std::byte{0});

    for (const auto& bytes : packets) {
        const auto packet = udp_rtp::rtp::parse_rtp_packet(bytes);
        if (!packet) {
            return false;
        }
        std::array<udp_rtp::rtp::rfc4175_scan_line_header, max_test_lines>
            headers{};
        const auto payload = udp_rtp::rtp::parse_rfc4175_payload_header(
            packet.value().payload, headers);
        if (!payload) {
            return false;
        }

        std::size_t data_offset = payload.value().payload_header_bytes;
        for (std::size_t index = 0;
             index < payload.value().scan_line_header_count;
             ++index) {
            const auto& header = headers[index];
            if (!udp_rtp::rtp::
                    validate_progressive_ycbcr_422_8_scan_line_header(header)) {
                return false;
            }
            std::size_t row = header.line_number;
            if (format.line_numbering ==
                udp_rtp::video::line_numbering_mode::
                    explicit_first_active_line) {
                if (header.line_number < format.first_active_line) {
                    return false;
                }
                row -= format.first_active_line;
            }
            const auto destination_offset =
                row * row_bytes + static_cast<std::size_t>(header.pixel_offset) * 2U;
            if (row >= format.height ||
                destination_offset + header.length_bytes >
                    reconstructed.size()) {
                return false;
            }
            const auto converted =
                udp_rtp::rtp::convert_rfc4175_422_8_to_yuyv(
                    packet.value().payload.subspan(
                        data_offset, header.length_bytes),
                    std::span<std::byte>{reconstructed}.subspan(
                        destination_offset, header.length_bytes));
            if (!converted) {
                return false;
            }
            data_offset += header.length_bytes;
        }
    }
    return true;
}

void exact_single_packet_test(test_context& context) {
    const auto format = make_format(2, 1);
    constexpr std::array frame_bytes{
        std::byte{0x11}, std::byte{0x22}, std::byte{0x33}, std::byte{0x44}};
    const udp_rtp::video::const_frame_view frame{
        frame_bytes, 4, format};

    auto config = make_config(52);
    config.initial_extended_sequence_number = 0x1234abcd;
    config.initial_timestamp = 0x55667788;
    udp_rtp::rtp::rfc4175_packetizer packetizer;
    context.expect_true(
        packetizer.configure(config, format).has_value(),
        "exact-boundary packetizer configures");

    collecting_sink sink;
    context.expect_true(
        packetizer.packetize(frame, sink).has_value(),
        "single-packet frame packetizes");
    context.expect_equal(
        sink.packets.size(), std::size_t{1}, "frame fits one packet");
    if (sink.packets.size() != 1) {
        return;
    }

    constexpr std::array expected{
        std::byte{0x80}, std::byte{0xf0}, std::byte{0xab}, std::byte{0xcd},
        std::byte{0x55}, std::byte{0x66}, std::byte{0x77}, std::byte{0x88},
        std::byte{0x10}, std::byte{0x20}, std::byte{0x30}, std::byte{0x40},
        std::byte{0x12}, std::byte{0x34},
        std::byte{0x00}, std::byte{0x04}, std::byte{0x00}, std::byte{0x00},
        std::byte{0x00}, std::byte{0x00},
        std::byte{0x22}, std::byte{0x11}, std::byte{0x44}, std::byte{0x33}};
    context.expect_bytes_equal(
        sink.packets.front(), expected,
        "single packet has exact RTP, RFC 4175, and Cb-Y-Cr-Y bytes");
    context.expect_equal(
        sink.packets.front().size(), std::size_t{24},
        "RTP packet exactly reaches the configured MTU boundary");
}

void pgroup_fragmentation_and_boundary_test(test_context& context) {
    const auto format = make_format(4, 1);
    const auto data = make_frame_data(format, 8);
    const udp_rtp::video::const_frame_view frame{data, 8, format};

    udp_rtp::rtp::rfc4175_packetizer exact_packetizer;
    context.expect_true(
        exact_packetizer.configure(make_config(56), format).has_value(),
        "eight video bytes fit an exact MTU");
    collecting_sink exact_sink;
    context.expect_true(
        exact_packetizer.packetize(frame, exact_sink).has_value(),
        "exact-MTU frame packetizes");
    context.expect_equal(
        exact_sink.packets.size(), std::size_t{1},
        "exact MTU uses one packet");
    if (!exact_sink.packets.empty()) {
        context.expect_equal(
            exact_sink.packets.front().size(), std::size_t{28},
            "exact MTU subtracts IPv4 and UDP headers");
    }

    udp_rtp::rtp::rfc4175_packetizer smaller_packetizer;
    context.expect_true(
        smaller_packetizer.configure(make_config(55), format).has_value(),
        "one-byte-smaller MTU still carries one pgroup");
    collecting_sink smaller_sink;
    context.expect_true(
        smaller_packetizer.packetize(frame, smaller_sink).has_value(),
        "one-byte-smaller MTU replans the frame");
    context.expect_equal(
        smaller_sink.packets.size(), std::size_t{2},
        "one-byte MTU reduction splits only at a pgroup boundary");
    for (std::size_t index = 0; index < smaller_sink.packets.size(); ++index) {
        const auto packet =
            udp_rtp::rtp::parse_rtp_packet(smaller_sink.packets[index]);
        context.expect_true(packet.has_value(), "fragment RTP packet parses");
        if (!packet) {
            continue;
        }
        std::array<udp_rtp::rtp::rfc4175_scan_line_header, 1> headers{};
        const auto payload = udp_rtp::rtp::parse_rfc4175_payload_header(
            packet.value().payload, headers);
        context.expect_true(payload.has_value(), "fragment payload parses");
        if (!payload) {
            continue;
        }
        context.expect_equal(
            headers[0].length_bytes, std::uint16_t{4},
            "each re-planned fragment is one complete pgroup");
        context.expect_equal(
            headers[0].pixel_offset,
            static_cast<std::uint16_t>(index * 2U),
            "fragment offset is expressed in pixels");
        context.expect_equal(
            packet.value().header.marker, index + 1U == smaller_sink.packets.size(),
            "only the final fragment carries the marker");
    }

    const auto wide_format = make_format(20, 1);
    const auto wide_data = make_frame_data(wide_format, 40);
    const udp_rtp::video::const_frame_view wide_frame{
        wide_data, 40, wide_format};
    udp_rtp::rtp::rfc4175_packetizer narrow_packetizer;
    context.expect_true(
        narrow_packetizer.configure(make_config(52), wide_format).has_value(),
        "minimum pgroup packetizer configures");
    collecting_sink narrow_sink;
    context.expect_true(
        narrow_packetizer.packetize(wide_frame, narrow_sink).has_value(),
        "one scan line fragments into many packets");
    context.expect_equal(
        narrow_sink.packets.size(), std::size_t{10},
        "twenty-pixel line becomes ten pgroup packets");
}

void multiple_lines_stride_and_numbering_test(test_context& context) {
    auto format = make_format(4, 3);
    format.line_numbering =
        udp_rtp::video::line_numbering_mode::explicit_first_active_line;
    format.first_active_line = 100;
    constexpr std::size_t stride_bytes = 12;
    const auto data = make_frame_data(format, stride_bytes);
    const udp_rtp::video::const_frame_view frame{
        data, stride_bytes, format};

    udp_rtp::rtp::rfc4175_packetizer packetizer;
    context.expect_true(
        packetizer.configure(make_config(84), format).has_value(),
        "multi-line packetizer configures");
    collecting_sink sink;
    context.expect_true(
        packetizer.packetize(frame, sink).has_value(),
        "strided frame packetizes");
    context.expect_equal(
        sink.packets.size(), std::size_t{1},
        "three scan lines share one packet when all headers fit");
    if (sink.packets.empty()) {
        return;
    }

    const auto packet = udp_rtp::rtp::parse_rtp_packet(sink.packets.front());
    context.expect_true(packet.has_value(), "multi-line RTP packet parses");
    if (!packet) {
        return;
    }
    std::array<udp_rtp::rtp::rfc4175_scan_line_header, 3> headers{};
    const auto payload = udp_rtp::rtp::parse_rfc4175_payload_header(
        packet.value().payload, headers);
    context.expect_true(payload.has_value(), "multi-line payload parses");
    if (payload) {
        context.expect_equal(
            payload.value().scan_line_header_count, std::size_t{3},
            "one six-byte header is emitted per line");
    }
    for (std::size_t index = 0; index < headers.size(); ++index) {
        context.expect_equal(
            headers[index].line_number,
            static_cast<std::uint16_t>(100U + index),
            "explicit active-line mapping is applied");
        context.expect_equal(
            headers[index].pixel_offset, std::uint16_t{0},
            "complete lines start at pixel zero");
        context.expect_equal(
            headers[index].continuation, index + 1U < headers.size(),
            "continuation bits describe the header chain");
    }

    std::vector<std::byte> reconstructed;
    context.expect_true(
        reconstruct_packets(sink.packets, format, reconstructed),
        "multi-line packet data decodes");
    const auto expected = tight_active_frame(data, format, stride_bytes);
    context.expect_bytes_equal(
        reconstructed, expected,
        "packetization ignores stride padding and reconstructs active YUYV");
}

void standard_and_jumbo_mtu_test(test_context& context) {
    const auto format = make_format(1920, 2, 60'000, 1001);
    constexpr std::size_t stride_bytes = 3840;
    const auto data = make_frame_data(format, stride_bytes);
    const udp_rtp::video::const_frame_view frame{
        data, stride_bytes, format};
    const auto expected = tight_active_frame(data, format, stride_bytes);

    for (const auto path_mtu : {std::size_t{1500}, std::size_t{9000}}) {
        udp_rtp::rtp::rfc4175_packetizer packetizer;
        context.expect_true(
            packetizer.configure(make_config(path_mtu), format).has_value(),
            "runtime MTU packetizer configures");
        collecting_sink sink;
        context.expect_true(
            packetizer.packetize(frame, sink).has_value(),
            "practical frame packetizes");
        context.expect_true(!sink.packets.empty(), "practical frame emits packets");
        for (const auto& packet : sink.packets) {
            context.expect_true(
                packet.size() <= path_mtu - 20U - 8U,
                "every RTP packet remains under the IPv4 UDP payload ceiling");
        }
        if (path_mtu == 9000) {
            context.expect_equal(
                sink.packets.size(), std::size_t{1},
                "jumbo MTU combines two 1920-pixel lines");
        } else {
            context.expect_true(
                sink.packets.size() > 1,
                "standard MTU fragments the practical frame");
        }
        std::vector<std::byte> reconstructed;
        context.expect_true(
            reconstruct_packets(sink.packets, format, reconstructed),
            "MTU-planned packets decode");
        context.expect_bytes_equal(
            reconstructed, expected,
            "decoded MTU-planned packets exactly restore YUYV");
    }
}

void sequence_and_marker_wrap_test(test_context& context) {
    const auto format = make_format(4, 1);
    const auto data = make_frame_data(format, 8);
    const udp_rtp::video::const_frame_view frame{data, 8, format};

    for (const auto initial_sequence :
         {std::uint32_t{0x0000ffff}, std::uint32_t{0xffffffff}}) {
        auto config = make_config(55);
        config.initial_extended_sequence_number = initial_sequence;
        udp_rtp::rtp::rfc4175_packetizer packetizer;
        context.expect_true(
            packetizer.configure(config, format).has_value(),
            "sequence-edge packetizer configures");
        collecting_sink sink;
        context.expect_true(
            packetizer.packetize(frame, sink).has_value(),
            "sequence-edge frame packetizes");
        context.expect_equal(
            sink.packets.size(), std::size_t{2},
            "sequence-edge test produces two packets");
        for (std::size_t index = 0; index < sink.packets.size(); ++index) {
            const auto packet =
                udp_rtp::rtp::parse_rtp_packet(sink.packets[index]);
            context.expect_true(
                packet.has_value(), "sequence-edge RTP packet parses");
            if (!packet) {
                continue;
            }
            const auto high = udp_rtp::rtp::parse_rfc4175_extended_sequence(
                packet.value().payload);
            context.expect_true(
                high.has_value(), "sequence-edge high word parses");
            if (!high) {
                continue;
            }
            const auto effective =
                udp_rtp::rtp::compose_extended_sequence_number(
                    high.value(), packet.value().header.sequence_number);
            context.expect_equal(
                effective,
                static_cast<std::uint32_t>(initial_sequence +
                    static_cast<std::uint32_t>(index)),
                "low RTP and high RFC 4175 sequence words carry and wrap");
            context.expect_equal(
                packet.value().header.marker,
                index + 1U == sink.packets.size(),
                "marker is set only on the final packet");
        }
    }
}

class timestamp_checking_sink final : public udp_rtp::rtp::packet_sink {
public:
    timestamp_checking_sink(
        const std::uint32_t initial_timestamp,
        const std::uint32_t clock_rate,
        const std::uint32_t rate_numerator,
        const std::uint32_t rate_denominator) noexcept
        : initial_timestamp_(initial_timestamp),
          clock_rate_(clock_rate),
          rate_numerator_(rate_numerator),
          rate_denominator_(rate_denominator) {}

    [[nodiscard]] udp_rtp::result<void> emit(
        const std::span<const std::byte> bytes) noexcept override {
        const auto packet = udp_rtp::rtp::parse_rtp_packet(bytes);
        if (!packet || !packet.value().header.marker) {
            valid_ = false;
            return udp_rtp::result<void>::success();
        }
        const auto elapsed_ticks =
            frame_index_ * static_cast<std::uint64_t>(clock_rate_) *
            static_cast<std::uint64_t>(rate_denominator_) /
            static_cast<std::uint64_t>(rate_numerator_);
        const auto expected = initial_timestamp_ +
            static_cast<std::uint32_t>(elapsed_ticks);
        if (packet.value().header.timestamp != expected) {
            valid_ = false;
        }
        last_timestamp_ = packet.value().header.timestamp;
        ++frame_index_;
        return udp_rtp::result<void>::success();
    }

    [[nodiscard]] bool valid() const noexcept { return valid_; }
    [[nodiscard]] std::uint64_t frame_count() const noexcept {
        return frame_index_;
    }
    [[nodiscard]] std::uint32_t last_timestamp() const noexcept {
        return last_timestamp_;
    }

private:
    std::uint32_t initial_timestamp_{0};
    std::uint32_t clock_rate_{0};
    std::uint32_t rate_numerator_{0};
    std::uint32_t rate_denominator_{0};
    std::uint64_t frame_index_{0};
    std::uint32_t last_timestamp_{0};
    bool valid_{true};
};

void rational_timestamp_progression_test(test_context& context) {
    constexpr std::uint64_t frame_count = 120'001;
    constexpr std::uint32_t initial_timestamp = 0xfffffff0;
    for (const auto rate :
         {udp_rtp::video::rational_rate{30'000, 1001},
          udp_rtp::video::rational_rate{60'000, 1001}}) {
        const auto format = make_format(2, 1, rate.numerator, rate.denominator);
        const auto data = make_frame_data(format, 4);
        const udp_rtp::video::const_frame_view frame{data, 4, format};
        auto config = make_config(52);
        config.initial_timestamp = initial_timestamp;
        udp_rtp::rtp::rfc4175_packetizer packetizer;
        context.expect_true(
            packetizer.configure(config, format).has_value(),
            "fractional-rate packetizer configures");
        timestamp_checking_sink sink(
            initial_timestamp,
            format.rtp_clock_rate,
            rate.numerator,
            rate.denominator);
        bool packetized = true;
        for (std::uint64_t index = 0; index < frame_count; ++index) {
            if (!packetizer.packetize(frame, sink)) {
                packetized = false;
                break;
            }
        }
        context.expect_true(packetized, "long fractional-rate run packetizes");
        context.expect_true(
            sink.valid(),
            "every timestamp equals the frame-index rational calculation");
        context.expect_equal(
            sink.frame_count(), frame_count,
            "fractional-rate test observes every frame");
        const auto expected_last = initial_timestamp +
            static_cast<std::uint32_t>(
                (frame_count - 1U) * format.rtp_clock_rate * rate.denominator /
                rate.numerator);
        context.expect_equal(
            sink.last_timestamp(), expected_last,
            "long-run timestamp and 32-bit wrap are exact");
    }
}

void validation_and_reconfiguration_test(test_context& context) {
    const auto format = make_format(2, 1);
    const auto data = make_frame_data(format, 4);
    const udp_rtp::video::const_frame_view frame{data, 4, format};
    collecting_sink sink;
    udp_rtp::rtp::rfc4175_packetizer packetizer;

    context.expect_error(
        packetizer.packetize(frame, sink).error_value(),
        error_code::not_open,
        "unconfigured packetizer rejects frames");
    context.expect_error(
        packetizer.reconfigure_stream(format).error_value(),
        error_code::not_open,
        "unconfigured packetizer rejects reconfiguration");

    auto odd_format = format;
    odd_format.width = 3;
    context.expect_error(
        packetizer.configure(make_config(1500), odd_format).error_value(),
        error_code::unsupported_configuration,
        "odd YUYV width is rejected");
    auto unsupported_scan = format;
    unsupported_scan.scanning =
        static_cast<udp_rtp::video::scan_mode>(99);
    context.expect_error(
        packetizer.configure(make_config(1500), unsupported_scan).error_value(),
        error_code::unsupported_configuration,
        "unsupported scan mode is rejected");
    auto invalid_payload_type = make_config(1500);
    invalid_payload_type.payload_type = 128;
    context.expect_error(
        packetizer.configure(invalid_payload_type, format).error_value(),
        error_code::invalid_argument,
        "non-seven-bit RTP payload type is rejected");
    context.expect_error(
        packetizer.configure(make_config(51), format).error_value(),
        error_code::datagram_too_large,
        "MTU that cannot carry one pgroup is rejected");

    context.expect_true(
        packetizer.configure(make_config(52), format).has_value(),
        "valid packetizer configures after rejected attempts");
    const udp_rtp::video::const_frame_view small_frame{
        std::span<const std::byte>{data}.first(3), 4, format};
    context.expect_error(
        packetizer.packetize(small_frame, sink).error_value(),
        error_code::buffer_too_small,
        "too-small frame storage is rejected");
    const udp_rtp::video::const_frame_view short_stride{
        data, 3, format};
    context.expect_error(
        packetizer.packetize(short_stride, sink).error_value(),
        error_code::invalid_argument,
        "too-small YUYV stride is rejected");

    const auto new_format = make_format(4, 1, 60'000, 1001);
    context.expect_true(
        packetizer.reconfigure_stream(new_format).has_value(),
        "valid between-frame stream reconfiguration succeeds");
    context.expect_error(
        packetizer.packetize(frame, sink).error_value(),
        error_code::unsupported_configuration,
        "old-format frame is rejected after reconfiguration");
    const auto new_data = make_frame_data(new_format, 8);
    const udp_rtp::video::const_frame_view new_frame{
        new_data, 8, new_format};
    context.expect_true(
        packetizer.packetize(new_frame, sink).has_value(),
        "new-format frame packetizes after reconfiguration");

    reconfiguring_sink reentrant_sink(packetizer, new_format);
    context.expect_true(
        packetizer.packetize(new_frame, reentrant_sink).has_value(),
        "packetizer completes when sink attempts nested reconfiguration");
    context.expect_true(reentrant_sink.called,
        "nested reconfiguration sink is invoked");
    context.expect_error(
        reentrant_sink.reconfigure_error,
        error_code::invalid_argument,
        "packetizer rejects reconfiguration while a frame is in progress");

    auto overflowing_lines = format;
    overflowing_lines.height = 2;
    overflowing_lines.line_numbering =
        udp_rtp::video::line_numbering_mode::explicit_first_active_line;
    overflowing_lines.first_active_line = 32'767;
    context.expect_error(
        packetizer.reconfigure_stream(overflowing_lines).error_value(),
        error_code::unsupported_configuration,
        "active line-number mapping cannot exceed fifteen bits");
}

} // namespace

namespace udp_rtp::tests {

std::span<const test_case> rfc4175_packetizer_test_cases() noexcept {
    static constexpr std::array tests{
        test_case{"RFC 4175 exact single packet", exact_single_packet_test},
        test_case{
            "RFC 4175 pgroup fragmentation and MTU boundary",
            pgroup_fragmentation_and_boundary_test},
        test_case{
            "RFC 4175 multiple lines, stride, and numbering",
            multiple_lines_stride_and_numbering_test},
        test_case{
            "RFC 4175 standard and jumbo MTU planning",
            standard_and_jumbo_mtu_test},
        test_case{
            "RFC 4175 sequence and marker wrap",
            sequence_and_marker_wrap_test},
        test_case{
            "RFC 4175 rational timestamp progression",
            rational_timestamp_progression_test},
        test_case{
            "RFC 4175 packetizer validation and reconfiguration",
            validation_and_reconfiguration_test},
    };
    return tests;
}

} // namespace udp_rtp::tests
