#include "udp_rtp/rtp/rfc4175_packetizer.hpp"

#include <algorithm>
#include <new>
#include <utility>
#include <vector>

#include "udp_rtp/rtp/rfc4175.hpp"
#include "udp_rtp/rtp/rtp_header.hpp"

namespace udp_rtp::rtp {
namespace {

struct frame_fragment {
    std::size_t source_offset_bytes{0};
    std::size_t length_bytes{0};
};

class activity_guard {
public:
    explicit activity_guard(bool& active) noexcept : active_(active) {
        active_ = true;
    }

    ~activity_guard() { active_ = false; }

    activity_guard(const activity_guard&) = delete;
    activity_guard& operator=(const activity_guard&) = delete;

private:
    bool& active_;
};

[[nodiscard]] bool same_chroma_position(
    const std::optional<video::chroma_position>& left,
    const std::optional<video::chroma_position>& right) noexcept {
    if (left.has_value() != right.has_value()) {
        return false;
    }
    return !left || (left->cb == right->cb && left->cr == right->cr);
}

[[nodiscard]] bool same_format(
    const video::video_stream_format& left,
    const video::video_stream_format& right) noexcept {
    return left.width == right.width && left.height == right.height &&
        left.frame_rate.numerator == right.frame_rate.numerator &&
        left.frame_rate.denominator == right.frame_rate.denominator &&
        left.format == right.format && left.scanning == right.scanning &&
        left.rtp_clock_rate == right.rtp_clock_rate &&
        left.line_numbering == right.line_numbering &&
        left.first_active_line == right.first_active_line &&
        left.configured_colorimetry == right.configured_colorimetry &&
        same_chroma_position(
            left.configured_chroma_position,
            right.configured_chroma_position);
}

[[nodiscard]] std::uint16_t mapped_line_number(
    const video::video_stream_format& format,
    const std::size_t row) noexcept {
    if (format.line_numbering ==
        video::line_numbering_mode::explicit_first_active_line) {
        return static_cast<std::uint16_t>(
            static_cast<std::size_t>(format.first_active_line) + row);
    }
    return static_cast<std::uint16_t>(row);
}

} // namespace

class rfc4175_packetizer::implementation {
public:
    [[nodiscard]] result<void> configure(
        const rfc4175_packetizer_config& config,
        const video::video_stream_format& format) noexcept {
        if (packetizing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }
        if (config.payload_type > 127U) {
            return result<void>::failure(
                make_error(error_code::invalid_argument));
        }

        auto storage = make_storage(config.packet_size, format);
        if (!storage) {
            return result<void>::failure(storage.error_value());
        }

        config_ = config;
        format_ = format;
        packet_buffer_ = std::move(storage.value().packet_buffer);
        scan_line_headers_ = std::move(storage.value().scan_line_headers);
        fragments_ = std::move(storage.value().fragments);
        max_packet_bytes_ = packet_buffer_.size();
        next_sequence_number_ = config.initial_extended_sequence_number;
        current_timestamp_ = config.initial_timestamp;
        timestamp_numerator_ =
            static_cast<std::uint64_t>(format.rtp_clock_rate) *
            static_cast<std::uint64_t>(format.frame_rate.denominator);
        timestamp_denominator_ = format.frame_rate.numerator;
        timestamp_remainder_ = 0;
        configured_ = true;
        return result<void>::success();
    }

    [[nodiscard]] result<void> reconfigure_stream(
        const video::video_stream_format& format) noexcept {
        if (!configured_) {
            return result<void>::failure(make_error(error_code::not_open));
        }
        if (packetizing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }

        const auto validation = video::validate_video_stream_format(format);
        if (!validation) {
            return result<void>::failure(validation.error_value());
        }

        try {
            std::vector<rfc4175_scan_line_header> new_headers(format.height);
            std::vector<frame_fragment> new_fragments(format.height);
            scan_line_headers_.swap(new_headers);
            fragments_.swap(new_fragments);
        } catch (const std::bad_alloc&) {
            return result<void>::failure(
                make_error(error_code::platform_error));
        }

        format_ = format;
        timestamp_numerator_ =
            static_cast<std::uint64_t>(format.rtp_clock_rate) *
            static_cast<std::uint64_t>(format.frame_rate.denominator);
        timestamp_denominator_ = format.frame_rate.numerator;
        timestamp_remainder_ = 0;
        return result<void>::success();
    }

    [[nodiscard]] result<void> packetize(
        const video::const_frame_view& frame,
        packet_sink& sink) noexcept {
        if (!configured_) {
            return result<void>::failure(make_error(error_code::not_open));
        }
        if (packetizing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }
        const activity_guard activity(packetizing_);
        const auto frame_validation = video::validate_frame_view(frame);
        if (!frame_validation) {
            return result<void>::failure(frame_validation.error_value());
        }
        if (!same_format(frame.format, format_)) {
            return result<void>::failure(
                make_error(error_code::unsupported_configuration));
        }

        const auto row_bytes = static_cast<std::size_t>(format_.width) * 2U;
        std::size_t row = 0;
        std::size_t row_offset_bytes = 0;
        while (row < static_cast<std::size_t>(format_.height)) {
            const auto fragment_count = plan_packet(
                frame, row_bytes, row, row_offset_bytes);
            if (fragment_count == 0) {
                return result<void>::failure(
                    make_error(error_code::datagram_too_large));
            }

            const bool final_packet =
                row == static_cast<std::size_t>(format_.height);
            const auto packet_bytes = serialize_packet(
                frame, fragment_count, final_packet);
            if (!packet_bytes) {
                return result<void>::failure(packet_bytes.error_value());
            }

            const auto emitted = sink.emit(
                std::span<const std::byte>{packet_buffer_}.first(
                    packet_bytes.value()));
            if (!emitted) {
                return emitted;
            }
            next_sequence_number_ =
                next_extended_sequence_number(next_sequence_number_);
        }

        advance_timestamp();
        return result<void>::success();
    }

private:
    struct storage {
        std::vector<std::byte> packet_buffer;
        std::vector<rfc4175_scan_line_header> scan_line_headers;
        std::vector<frame_fragment> fragments;
    };

    [[nodiscard]] static result<storage> make_storage(
        const net::udp_packet_size_request& packet_size,
        const video::video_stream_format& format) noexcept {
        const auto validation = video::validate_video_stream_format(format);
        if (!validation) {
            return result<storage>::failure(validation.error_value());
        }

        net::rfc4175_packet_size_request sizing_request;
        sizing_request.udp = packet_size;
        sizing_request.rtp_header_bytes = rtp_fixed_header_bytes;
        sizing_request.extended_sequence_bytes =
            rfc4175_extended_sequence_bytes;
        sizing_request.scan_line_header_count = 1;
        sizing_request.scan_line_header_bytes =
            rfc4175_scan_line_header_bytes;
        sizing_request.pgroup_bytes = rfc4175_ycbcr_422_8_pgroup_bytes;
        const auto limits =
            net::calculate_rfc4175_packet_size_limits(sizing_request);
        if (!limits) {
            return result<storage>::failure(limits.error_value());
        }

        try {
            storage allocated;
            allocated.packet_buffer.resize(limits.value().max_rtp_packet_bytes);
            allocated.scan_line_headers.resize(format.height);
            allocated.fragments.resize(format.height);
            return result<storage>::success(std::move(allocated));
        } catch (const std::bad_alloc&) {
            return result<storage>::failure(
                make_error(error_code::platform_error));
        }
    }

    [[nodiscard]] std::size_t plan_packet(
        const video::const_frame_view& frame,
        const std::size_t row_bytes,
        std::size_t& row,
        std::size_t& row_offset_bytes) noexcept {
        constexpr auto fixed_packet_bytes =
            rtp_fixed_header_bytes + rfc4175_extended_sequence_bytes;
        std::size_t remaining_packet_bytes =
            max_packet_bytes_ - fixed_packet_bytes;
        std::size_t fragment_count = 0;

        while (row < static_cast<std::size_t>(format_.height)) {
            constexpr auto minimum_fragment_bytes =
                rfc4175_scan_line_header_bytes +
                rfc4175_ycbcr_422_8_pgroup_bytes;
            if (remaining_packet_bytes < minimum_fragment_bytes) {
                break;
            }

            const auto unaligned_capacity =
                remaining_packet_bytes - rfc4175_scan_line_header_bytes;
            const auto fragment_capacity = unaligned_capacity -
                (unaligned_capacity % rfc4175_ycbcr_422_8_pgroup_bytes);
            const auto line_remaining = row_bytes - row_offset_bytes;
            const auto fragment_bytes =
                std::min(line_remaining, fragment_capacity);

            scan_line_headers_[fragment_count] = {
                static_cast<std::uint16_t>(fragment_bytes),
                mapped_line_number(format_, row),
                false,
                static_cast<std::uint16_t>(row_offset_bytes / 2U),
                false};
            fragments_[fragment_count] = {
                row * frame.stride_bytes + row_offset_bytes,
                fragment_bytes};
            ++fragment_count;
            remaining_packet_bytes -=
                rfc4175_scan_line_header_bytes + fragment_bytes;
            row_offset_bytes += fragment_bytes;

            if (row_offset_bytes == row_bytes) {
                ++row;
                row_offset_bytes = 0;
            } else {
                break;
            }
        }

        for (std::size_t index = 0; index < fragment_count; ++index) {
            scan_line_headers_[index].continuation =
                index + 1U < fragment_count;
        }
        return fragment_count;
    }

    [[nodiscard]] result<std::size_t> serialize_packet(
        const video::const_frame_view& frame,
        const std::size_t fragment_count,
        const bool final_packet) noexcept {
        const rtp_header header{
            final_packet,
            config_.payload_type,
            extended_sequence_low(next_sequence_number_),
            current_timestamp_,
            config_.ssrc};
        const auto rtp_result = serialize_rtp_header(header, packet_buffer_);
        if (!rtp_result) {
            return result<std::size_t>::failure(rtp_result.error_value());
        }

        const auto payload_headers = serialize_rfc4175_payload_headers(
            extended_sequence_high(next_sequence_number_),
            std::span<const rfc4175_scan_line_header>{scan_line_headers_}.first(
                fragment_count),
            std::span<std::byte>{packet_buffer_}.subspan(
                rtp_fixed_header_bytes));
        if (!payload_headers) {
            return result<std::size_t>::failure(
                payload_headers.error_value());
        }

        std::size_t output_offset =
            rtp_fixed_header_bytes + payload_headers.value();
        for (std::size_t index = 0; index < fragment_count; ++index) {
            const auto& fragment = fragments_[index];
            const auto converted = convert_yuyv_422_8_to_rfc4175(
                frame.data.subspan(
                    fragment.source_offset_bytes,
                    fragment.length_bytes),
                std::span<std::byte>{packet_buffer_}.subspan(
                    output_offset,
                    fragment.length_bytes));
            if (!converted) {
                return result<std::size_t>::failure(converted.error_value());
            }
            output_offset += fragment.length_bytes;
        }
        return result<std::size_t>::success(output_offset);
    }

    void advance_timestamp() noexcept {
        timestamp_remainder_ += timestamp_numerator_;
        const auto delta = timestamp_remainder_ / timestamp_denominator_;
        timestamp_remainder_ %= timestamp_denominator_;
        current_timestamp_ += static_cast<std::uint32_t>(delta);
    }

    rfc4175_packetizer_config config_{};
    video::video_stream_format format_{};
    std::vector<std::byte> packet_buffer_;
    std::vector<rfc4175_scan_line_header> scan_line_headers_;
    std::vector<frame_fragment> fragments_;
    std::size_t max_packet_bytes_{0};
    std::uint32_t next_sequence_number_{0};
    std::uint32_t current_timestamp_{0};
    std::uint64_t timestamp_numerator_{0};
    std::uint32_t timestamp_denominator_{1};
    std::uint64_t timestamp_remainder_{0};
    bool packetizing_{false};
    bool configured_{false};
};

rfc4175_packetizer::rfc4175_packetizer()
    : implementation_(std::make_unique<implementation>()) {}

rfc4175_packetizer::~rfc4175_packetizer() = default;

rfc4175_packetizer::rfc4175_packetizer(
    rfc4175_packetizer&& other) noexcept = default;

rfc4175_packetizer& rfc4175_packetizer::operator=(
    rfc4175_packetizer&& other) noexcept = default;

result<void> rfc4175_packetizer::configure(
    const rfc4175_packetizer_config& config,
    const video::video_stream_format& format) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->configure(config, format);
}

result<void> rfc4175_packetizer::reconfigure_stream(
    const video::video_stream_format& format) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->reconfigure_stream(format);
}

result<void> rfc4175_packetizer::packetize(
    const video::const_frame_view& frame,
    packet_sink& sink) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->packetize(frame, sink);
}

} // namespace udp_rtp::rtp
