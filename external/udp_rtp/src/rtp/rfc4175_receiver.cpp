#include "udp_rtp/rtp/rfc4175_receiver.hpp"

#include <algorithm>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

#include "udp_rtp/rtp/rfc4175.hpp"
#include "udp_rtp/rtp/rtp_header.hpp"

namespace udp_rtp::rtp {
namespace {

struct sequence_tag {
    std::uint32_t sequence_number{0};
    enum class state : std::uint8_t {
        empty,
        received,
        missing
    } status{state::empty};
    std::uint64_t packet_fingerprint{0};
    std::size_t packet_bytes{0};
};

struct frame_slot {
    std::vector<std::byte> frame_bytes;
    std::vector<std::uint8_t> received_pgroups;
    std::vector<missing_frame_region> missing_regions;
    rfc4175_receiver::clock::time_point first_seen{};
    rfc4175_receiver::clock::time_point last_seen{};
    std::uint32_t timestamp{0};
    std::uint32_t ssrc{0};
    std::size_t received_pgroup_count{0};
    bool marker_seen{false};
    bool active{false};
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

[[nodiscard]] bool add_would_overflow(
    const std::size_t left,
    const std::size_t right) noexcept {
    return left > std::numeric_limits<std::size_t>::max() - right;
}

enum class serial_order : std::uint8_t {
    equal,
    newer,
    older,
    ambiguous
};

// RFC 3550 serial-number comparisons are only defined within half the
// 32-bit sequence space. Keep the half-range case explicit rather than
// converting an unsigned difference to a signed integer out of range.
[[nodiscard]] serial_order compare_serial_numbers(
    const std::uint32_t left,
    const std::uint32_t right) noexcept {
    constexpr std::uint32_t half_sequence_space = 0x80000000U;
    const auto difference = left - right;
    if (difference == 0U) {
        return serial_order::equal;
    }
    if (difference == half_sequence_space) {
        return serial_order::ambiguous;
    }
    return difference < half_sequence_space
        ? serial_order::newer
        : serial_order::older;
}

[[nodiscard]] std::uint64_t packet_fingerprint(
    const std::span<const std::byte> packet) noexcept {
    constexpr std::uint64_t offset_basis = 14'695'981'039'346'656'037ULL;
    constexpr std::uint64_t prime = 1'099'511'628'211ULL;
    auto fingerprint = offset_basis;
    for (const auto value : packet) {
        fingerprint ^=
            static_cast<std::uint64_t>(std::to_integer<std::uint8_t>(value));
        fingerprint *= prime;
    }
    return fingerprint;
}

[[nodiscard]] result<std::size_t> mapped_row(
    const video::video_stream_format& format,
    const std::uint16_t line_number) noexcept {
    std::size_t row = line_number;
    if (format.line_numbering ==
        video::line_numbering_mode::explicit_first_active_line) {
        if (line_number < format.first_active_line) {
            return result<std::size_t>::failure(
                make_error(error_code::malformed_packet));
        }
        row -= format.first_active_line;
    }
    if (row >= format.height) {
        return result<std::size_t>::failure(
            make_error(error_code::malformed_packet));
    }
    return result<std::size_t>::success(row);
}

[[nodiscard]] bool wire_pgroup_matches_yuyv(
    const std::span<const std::byte> wire,
    const std::span<const std::byte> yuyv) noexcept {
    return yuyv[0] == wire[1] && yuyv[1] == wire[0] &&
        yuyv[2] == wire[3] && yuyv[3] == wire[2];
}

void copy_wire_pgroup_to_yuyv(
    const std::span<const std::byte> wire,
    const std::span<std::byte> yuyv) noexcept {
    yuyv[0] = wire[1];
    yuyv[1] = wire[0];
    yuyv[2] = wire[3];
    yuyv[3] = wire[2];
}

} // namespace

class rfc4175_receiver::implementation {
public:
    [[nodiscard]] result<void> configure(
        const rfc4175_receiver_config& config) noexcept {
        if (processing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }
        const auto validation = validate_config(config);
        if (!validation) {
            return validation;
        }

        const auto minimum_stride = video::minimum_stride_bytes(config.format);
        if (!minimum_stride) {
            return result<void>::failure(minimum_stride.error_value());
        }
        const auto output_stride = config.output_stride_bytes == 0
            ? minimum_stride.value()
            : config.output_stride_bytes;
        const auto frame_bytes = video::minimum_frame_buffer_bytes(
            config.format, output_stride);
        if (!frame_bytes) {
            return result<void>::failure(frame_bytes.error_value());
        }

        const auto pgroups_per_row =
            static_cast<std::size_t>(config.format.width) /
            rfc4175_ycbcr_422_8_pgroup_pixels;
        if (pgroups_per_row != 0 &&
            config.format.height >
                std::numeric_limits<std::size_t>::max() / pgroups_per_row) {
            return result<void>::failure(
                make_error(error_code::arithmetic_overflow));
        }
        const auto total_pgroups =
            pgroups_per_row * static_cast<std::size_t>(config.format.height);
        const auto payload_bytes =
            config.max_packet_bytes - rtp_fixed_header_bytes;
        const auto maximum_headers =
            (payload_bytes - rfc4175_extended_sequence_bytes) /
            rfc4175_scan_line_header_bytes;

        try {
            std::vector<rfc4175_scan_line_header> new_headers(maximum_headers);
            std::vector<sequence_tag> new_sequence_tags(
                config.reorder_window_packets + 1U);
            std::vector<frame_slot> new_slots(
                config.max_in_progress_frames);
            for (auto& slot : new_slots) {
                slot.frame_bytes.resize(frame_bytes.value());
                slot.received_pgroups.resize(total_pgroups);
                slot.missing_regions.reserve(total_pgroups);
            }

            config_ = config;
            output_stride_bytes_ = output_stride;
            row_bytes_ = minimum_stride.value();
            pgroups_per_row_ = pgroups_per_row;
            total_pgroups_ = total_pgroups;
            scan_line_headers_.swap(new_headers);
            sequence_tags_.swap(new_sequence_tags);
            frame_slots_.swap(new_slots);
        } catch (const std::bad_alloc&) {
            return result<void>::failure(
                make_error(error_code::platform_error));
        } catch (const std::length_error&) {
            return result<void>::failure(
                make_error(error_code::platform_error));
        }

        statistics_ = {};
        learned_ssrc_.reset();
        highest_sequence_number_ = 0;
        sequence_initialized_ = false;
        last_retired_timestamp_ = 0;
        retired_timestamp_initialized_ = false;
        configured_ = true;
        return result<void>::success();
    }

    [[nodiscard]] result<void> reconfigure_stream(
        const video::video_stream_format& format) noexcept {
        if (!configured_) {
            return result<void>::failure(make_error(error_code::not_open));
        }
        if (processing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }

        auto new_config = config_;
        new_config.format = format;
        const auto validation = validate_config(new_config);
        if (!validation) {
            return validation;
        }
        const auto minimum_stride = video::minimum_stride_bytes(format);
        if (!minimum_stride) {
            return result<void>::failure(minimum_stride.error_value());
        }
        const auto output_stride = new_config.output_stride_bytes == 0
            ? minimum_stride.value()
            : new_config.output_stride_bytes;
        const auto frame_bytes = video::minimum_frame_buffer_bytes(
            format, output_stride);
        if (!frame_bytes) {
            return result<void>::failure(frame_bytes.error_value());
        }
        const auto pgroups_per_row = static_cast<std::size_t>(format.width) /
            rfc4175_ycbcr_422_8_pgroup_pixels;
        if (pgroups_per_row != 0 &&
            format.height >
                std::numeric_limits<std::size_t>::max() / pgroups_per_row) {
            return result<void>::failure(
                make_error(error_code::arithmetic_overflow));
        }
        const auto total_pgroups =
            pgroups_per_row * static_cast<std::size_t>(format.height);
        const auto payload_bytes =
            new_config.max_packet_bytes - rtp_fixed_header_bytes;
        const auto maximum_headers =
            (payload_bytes - rfc4175_extended_sequence_bytes) /
            rfc4175_scan_line_header_bytes;

        try {
            std::vector<rfc4175_scan_line_header> new_headers(maximum_headers);
            std::vector<frame_slot> new_slots(new_config.max_in_progress_frames);
            for (auto& slot : new_slots) {
                slot.frame_bytes.resize(frame_bytes.value());
                slot.received_pgroups.resize(total_pgroups);
                slot.missing_regions.reserve(total_pgroups);
            }

            std::size_t discarded_frames = 0;
            for (const auto& slot : frame_slots_) {
                if (slot.active) {
                    ++discarded_frames;
                }
            }
            config_ = new_config;
            output_stride_bytes_ = output_stride;
            row_bytes_ = minimum_stride.value();
            pgroups_per_row_ = pgroups_per_row;
            total_pgroups_ = total_pgroups;
            scan_line_headers_.swap(new_headers);
            frame_slots_.swap(new_slots);
            statistics_.frames_dropped += discarded_frames;
            last_retired_timestamp_ = 0;
            retired_timestamp_ssrc_ = 0;
            retired_timestamp_initialized_ = false;
        } catch (const std::bad_alloc&) {
            return result<void>::failure(
                make_error(error_code::platform_error));
        } catch (const std::length_error&) {
            return result<void>::failure(
                make_error(error_code::platform_error));
        }
        return result<void>::success();
    }

    [[nodiscard]] result<packet_disposition> receive_packet(
        const std::span<const std::byte> packet,
        const clock::time_point arrival_time,
        frame_sink& sink) noexcept {
        if (!configured_) {
            return result<packet_disposition>::failure(
                make_error(error_code::not_open));
        }
        if (processing_) {
            return result<packet_disposition>::failure(
                make_error(error_code::invalid_argument));
        }
        const activity_guard activity(processing_);
        ++statistics_.packets_received;

        const auto expired = expire_frames_while_processing(arrival_time, sink);
        if (!expired) {
            return result<packet_disposition>::failure(expired.error_value());
        }
        if (packet.size() > config_.max_packet_bytes) {
            return malformed(make_error(error_code::malformed_packet));
        }

        const auto parsed_rtp = parse_rtp_packet(packet);
        if (!parsed_rtp) {
            return malformed(parsed_rtp.error_value());
        }
        const auto& rtp = parsed_rtp.value();
        if (rtp.header.payload_type != config_.payload_type) {
            ++statistics_.unexpected_payload_type_packets;
            return result<packet_disposition>::failure(
                make_error(error_code::unexpected_payload_type));
        }
        if (!ssrc_is_allowed(rtp.header.ssrc)) {
            ++statistics_.unexpected_ssrc_packets;
            return result<packet_disposition>::failure(
                make_error(error_code::unexpected_ssrc));
        }

        const auto parsed_payload = parse_rfc4175_payload_header(
            rtp.payload, scan_line_headers_);
        if (!parsed_payload) {
            return malformed(parsed_payload.error_value());
        }
        const auto& payload = parsed_payload.value();
        const auto extended_sequence = compose_extended_sequence_number(
            payload.extended_sequence_high,
            rtp.header.sequence_number);

        const auto fingerprint = packet_fingerprint(packet);
        const auto sequence_classification =
            classify_sequence(extended_sequence, fingerprint, packet.size());
        if (sequence_classification == packet_disposition::duplicate) {
            ++statistics_.duplicate_packets;
            return result<packet_disposition>::success(
                packet_disposition::duplicate);
        }
        if (sequence_classification == packet_disposition::stale) {
            ++statistics_.stale_packets;
            return result<packet_disposition>::success(
                packet_disposition::stale);
        }
        if (sequence_number_conflicts(
                extended_sequence, fingerprint, packet.size())) {
            return malformed(make_error(error_code::malformed_packet));
        }

        const auto geometry = validate_packet_geometry(rtp.payload, payload);
        if (!geometry) {
            return malformed(geometry.error_value());
        }
        if (!config_.expected_ssrc && !learned_ssrc_) {
            learned_ssrc_ = rtp.header.ssrc;
        }
        if (find_frame_slot(rtp.header.timestamp, rtp.header.ssrc) == nullptr &&
            timestamp_is_stale(rtp.header.timestamp, rtp.header.ssrc)) {
            ++statistics_.stale_packets;
            return result<packet_disposition>::success(
                packet_disposition::stale);
        }

        auto slot_result = obtain_frame_slot(
            rtp.header.timestamp, rtp.header.ssrc, arrival_time, sink);
        if (!slot_result) {
            return result<packet_disposition>::failure(
                slot_result.error_value());
        }
        auto& slot = *slot_result.value();
        const auto conflicts = validate_existing_fragments(
            slot, rtp.payload, payload);
        if (!conflicts) {
            return malformed(conflicts.error_value());
        }

        commit_sequence(extended_sequence, fingerprint, packet.size());
        apply_fragments(slot, rtp.payload, payload);
        slot.last_seen = arrival_time;
        slot.marker_seen = slot.marker_seen || rtp.header.marker;
        ++statistics_.packets_accepted;

        if (slot.received_pgroup_count == total_pgroups_) {
            const auto delivered = retire_frame(slot, true, false, false, sink);
            if (!delivered) {
                return result<packet_disposition>::failure(
                    delivered.error_value());
            }
        }
        return result<packet_disposition>::success(
            packet_disposition::accepted);
    }

    [[nodiscard]] result<void> expire_frames(
        const clock::time_point current_time,
        frame_sink& sink) noexcept {
        if (!configured_) {
            return result<void>::failure(make_error(error_code::not_open));
        }
        if (processing_) {
            return result<void>::failure(make_error(error_code::invalid_argument));
        }
        const activity_guard activity(processing_);
        return expire_frames_while_processing(current_time, sink);
    }

    [[nodiscard]] result<void> expire_frames_while_processing(
        const clock::time_point current_time,
        frame_sink& sink) noexcept {
        for (auto& slot : frame_slots_) {
            if (!slot.active || current_time < slot.last_seen ||
                current_time - slot.last_seen <
                    config_.incomplete_frame_timeout) {
                continue;
            }
            const auto retired = retire_frame(slot, false, true, false, sink);
            if (!retired) {
                return retired;
            }
        }
        return result<void>::success();
    }

    [[nodiscard]] rfc4175_receiver_stats statistics() const noexcept {
        return statistics_;
    }

private:
    [[nodiscard]] static result<void> validate_config(
        const rfc4175_receiver_config& config) noexcept {
        if (config.payload_type > 127U ||
            config.reorder_window_packets == 0 ||
            config.reorder_window_packets ==
                std::numeric_limits<std::size_t>::max() ||
            config.max_in_progress_frames == 0 ||
            config.incomplete_frame_timeout.count() <= 0) {
            return result<void>::failure(
                make_error(error_code::invalid_argument));
        }
        constexpr auto minimum_packet_bytes = rtp_fixed_header_bytes +
            rfc4175_extended_sequence_bytes +
            rfc4175_scan_line_header_bytes +
            rfc4175_ycbcr_422_8_pgroup_bytes;
        constexpr std::size_t maximum_udp_payload_bytes = 65'507;
        if (config.max_packet_bytes < minimum_packet_bytes ||
            config.max_packet_bytes > maximum_udp_payload_bytes) {
            return result<void>::failure(
                make_error(error_code::invalid_argument));
        }
        switch (config.incomplete_policy) {
        case incomplete_frame_policy::discard:
        case incomplete_frame_policy::deliver_with_missing_regions:
            break;
        default:
            return result<void>::failure(
                make_error(error_code::invalid_argument));
        }
        return video::validate_video_stream_format(config.format);
    }

    [[nodiscard]] bool ssrc_is_allowed(const std::uint32_t ssrc) const noexcept {
        if (config_.expected_ssrc) {
            return ssrc == *config_.expected_ssrc;
        }
        return !learned_ssrc_ || ssrc == *learned_ssrc_;
    }

    [[nodiscard]] result<packet_disposition> malformed(
        error error_value) noexcept {
        ++statistics_.malformed_packets;
        if (error_value.code == error_code::buffer_too_small) {
            error_value.code = error_code::malformed_packet;
        }
        return result<packet_disposition>::failure(error_value);
    }

    [[nodiscard]] packet_disposition classify_sequence(
        const std::uint32_t sequence_number,
        const std::uint64_t fingerprint,
        const std::size_t packet_bytes) const noexcept {
        const auto& tag = sequence_tags_[
            static_cast<std::size_t>(sequence_number) % sequence_tags_.size()];
        if (tag.status == sequence_tag::state::received &&
            tag.sequence_number == sequence_number &&
            tag.packet_fingerprint == fingerprint &&
            tag.packet_bytes == packet_bytes) {
            return packet_disposition::duplicate;
        }
        if (!sequence_initialized_) {
            return packet_disposition::accepted;
        }
        const auto order = compare_serial_numbers(
            sequence_number, highest_sequence_number_);
        if (order == serial_order::ambiguous) {
            return packet_disposition::stale;
        }
        if (order == serial_order::older &&
            static_cast<std::size_t>(
                highest_sequence_number_ - sequence_number) >
                config_.reorder_window_packets) {
            return packet_disposition::stale;
        }
        return packet_disposition::accepted;
    }

    [[nodiscard]] bool sequence_number_conflicts(
        const std::uint32_t sequence_number,
        const std::uint64_t fingerprint,
        const std::size_t packet_bytes) const noexcept {
        const auto& tag = sequence_tags_[
            static_cast<std::size_t>(sequence_number) % sequence_tags_.size()];
        return tag.status == sequence_tag::state::received &&
            tag.sequence_number == sequence_number &&
            (tag.packet_fingerprint != fingerprint ||
             tag.packet_bytes != packet_bytes);
    }

    void commit_sequence(
        const std::uint32_t sequence_number,
        const std::uint64_t fingerprint,
        const std::size_t packet_bytes) noexcept {
        if (!sequence_initialized_) {
            auto& tag = sequence_tags_[
                static_cast<std::size_t>(sequence_number) %
                sequence_tags_.size()];
            tag = {
                sequence_number,
                sequence_tag::state::received,
                fingerprint,
                packet_bytes};
            highest_sequence_number_ = sequence_number;
            sequence_initialized_ = true;
            return;
        }

        const auto order = compare_serial_numbers(
            sequence_number, highest_sequence_number_);
        if (order == serial_order::newer) {
            const auto difference = sequence_number - highest_sequence_number_;
            if (difference > 1U) {
                statistics_.lost_packets +=
                    static_cast<std::uint64_t>(difference - 1U);
                const auto tracked_gap = std::min<std::uint64_t>(
                    static_cast<std::uint64_t>(difference - 1U),
                    sequence_tags_.size());
                const auto first_tracked = sequence_number -
                    static_cast<std::uint32_t>(tracked_gap);
                for (std::uint64_t offset = 0; offset < tracked_gap; ++offset) {
                    const auto missing_sequence = first_tracked +
                        static_cast<std::uint32_t>(offset);
                    auto& missing_tag = sequence_tags_[
                        static_cast<std::size_t>(missing_sequence) %
                        sequence_tags_.size()];
                    missing_tag = {
                        missing_sequence,
                        sequence_tag::state::missing,
                        0,
                        0};
                }
            }
            highest_sequence_number_ = sequence_number;
        } else if (order == serial_order::older) {
            ++statistics_.reordered_packets;
            const auto& previous_tag = sequence_tags_[
                static_cast<std::size_t>(sequence_number) %
                sequence_tags_.size()];
            if (previous_tag.status == sequence_tag::state::missing &&
                previous_tag.sequence_number == sequence_number &&
                statistics_.lost_packets > 0) {
                --statistics_.lost_packets;
            }
        }
        auto& tag = sequence_tags_[
            static_cast<std::size_t>(sequence_number) % sequence_tags_.size()];
        tag = {
            sequence_number,
            sequence_tag::state::received,
            fingerprint,
            packet_bytes};
    }

    [[nodiscard]] result<void> validate_packet_geometry(
        const std::span<const std::byte> payload_bytes,
        const parsed_rfc4175_payload_header& payload) const noexcept {
        std::size_t data_offset = payload.payload_header_bytes;
        for (std::size_t index = 0;
             index < payload.scan_line_header_count;
             ++index) {
            const auto& header = scan_line_headers_[index];
            const auto profile_validation =
                validate_progressive_ycbcr_422_8_scan_line_header(header);
            if (!profile_validation) {
                return profile_validation;
            }
            const auto row = mapped_row(config_.format, header.line_number);
            if (!row) {
                return result<void>::failure(row.error_value());
            }
            const auto row_offset =
                static_cast<std::size_t>(header.pixel_offset) * 2U;
            if (row_offset > row_bytes_ ||
                header.length_bytes > row_bytes_ - row_offset ||
                add_would_overflow(data_offset, header.length_bytes) ||
                data_offset + header.length_bytes > payload_bytes.size()) {
                return result<void>::failure(
                    make_error(error_code::malformed_packet));
            }

            for (std::size_t prior = 0; prior < index; ++prior) {
                const auto& previous = scan_line_headers_[prior];
                if (previous.line_number != header.line_number) {
                    continue;
                }
                const auto previous_begin =
                    static_cast<std::size_t>(previous.pixel_offset) * 2U;
                const auto previous_end =
                    previous_begin + previous.length_bytes;
                const auto current_end = row_offset + header.length_bytes;
                if (row_offset < previous_end && previous_begin < current_end) {
                    return result<void>::failure(
                        make_error(error_code::malformed_packet));
                }
            }
            data_offset += header.length_bytes;
        }
        return result<void>::success();
    }

    [[nodiscard]] bool timestamp_is_stale(
        const std::uint32_t timestamp,
        const std::uint32_t ssrc) const noexcept {
        if (!retired_timestamp_initialized_ ||
            ssrc != retired_timestamp_ssrc_) {
            return false;
        }
        return compare_serial_numbers(timestamp, last_retired_timestamp_) !=
            serial_order::newer;
    }

    [[nodiscard]] frame_slot* find_frame_slot(
        const std::uint32_t timestamp,
        const std::uint32_t ssrc) noexcept {
        for (auto& slot : frame_slots_) {
            if (slot.active && slot.timestamp == timestamp &&
                slot.ssrc == ssrc) {
                return &slot;
            }
        }
        return nullptr;
    }

    [[nodiscard]] result<frame_slot*> obtain_frame_slot(
        const std::uint32_t timestamp,
        const std::uint32_t ssrc,
        const clock::time_point arrival_time,
        frame_sink& sink) noexcept {
        if (auto* existing = find_frame_slot(timestamp, ssrc)) {
            return result<frame_slot*>::success(existing);
        }

        frame_slot* selected = nullptr;
        for (auto& slot : frame_slots_) {
            if (!slot.active) {
                selected = &slot;
                break;
            }
            if (selected == nullptr || slot.first_seen < selected->first_seen) {
                selected = &slot;
            }
        }
        if (selected == nullptr) {
            return result<frame_slot*>::failure(
                make_error(error_code::platform_error));
        }
        if (selected->active) {
            const auto evicted = retire_frame(
                *selected, false, false, true, sink);
            if (!evicted) {
                return result<frame_slot*>::failure(evicted.error_value());
            }
        }

        std::fill(
            selected->frame_bytes.begin(),
            selected->frame_bytes.end(),
            std::byte{0});
        std::fill(
            selected->received_pgroups.begin(),
            selected->received_pgroups.end(),
            std::uint8_t{0});
        selected->missing_regions.clear();
        selected->first_seen = arrival_time;
        selected->last_seen = arrival_time;
        selected->timestamp = timestamp;
        selected->ssrc = ssrc;
        selected->received_pgroup_count = 0;
        selected->marker_seen = false;
        selected->active = true;
        return result<frame_slot*>::success(selected);
    }

    [[nodiscard]] result<void> validate_existing_fragments(
        const frame_slot& slot,
        const std::span<const std::byte> payload_bytes,
        const parsed_rfc4175_payload_header& payload) const noexcept {
        std::size_t data_offset = payload.payload_header_bytes;
        for (std::size_t index = 0;
             index < payload.scan_line_header_count;
             ++index) {
            const auto& header = scan_line_headers_[index];
            const auto row = mapped_row(config_.format, header.line_number);
            if (!row) {
                return result<void>::failure(row.error_value());
            }
            const auto first_pgroup =
                static_cast<std::size_t>(header.pixel_offset) /
                rfc4175_ycbcr_422_8_pgroup_pixels;
            const auto pgroup_count =
                static_cast<std::size_t>(header.length_bytes) /
                rfc4175_ycbcr_422_8_pgroup_bytes;
            for (std::size_t pgroup = 0; pgroup < pgroup_count; ++pgroup) {
                const auto coverage_index =
                    row.value() * pgroups_per_row_ + first_pgroup + pgroup;
                if (slot.received_pgroups[coverage_index] == 0U) {
                    continue;
                }
                const auto destination_offset =
                    row.value() * output_stride_bytes_ +
                    (first_pgroup + pgroup) *
                        rfc4175_ycbcr_422_8_pgroup_bytes;
                const auto source_offset = data_offset +
                    pgroup * rfc4175_ycbcr_422_8_pgroup_bytes;
                if (!wire_pgroup_matches_yuyv(
                        payload_bytes.subspan(
                            source_offset,
                            rfc4175_ycbcr_422_8_pgroup_bytes),
                        std::span<const std::byte>{slot.frame_bytes}.subspan(
                            destination_offset,
                            rfc4175_ycbcr_422_8_pgroup_bytes))) {
                    return result<void>::failure(
                        make_error(error_code::malformed_packet));
                }
            }
            data_offset += header.length_bytes;
        }
        return result<void>::success();
    }

    void apply_fragments(
        frame_slot& slot,
        const std::span<const std::byte> payload_bytes,
        const parsed_rfc4175_payload_header& payload) noexcept {
        std::size_t data_offset = payload.payload_header_bytes;
        for (std::size_t index = 0;
             index < payload.scan_line_header_count;
             ++index) {
            const auto& header = scan_line_headers_[index];
            const auto row = mapped_row(config_.format, header.line_number);
            const auto first_pgroup =
                static_cast<std::size_t>(header.pixel_offset) /
                rfc4175_ycbcr_422_8_pgroup_pixels;
            const auto pgroup_count =
                static_cast<std::size_t>(header.length_bytes) /
                rfc4175_ycbcr_422_8_pgroup_bytes;
            ++statistics_.fragments_received;
            for (std::size_t pgroup = 0; pgroup < pgroup_count; ++pgroup) {
                const auto coverage_index =
                    row.value() * pgroups_per_row_ + first_pgroup + pgroup;
                if (slot.received_pgroups[coverage_index] != 0U) {
                    ++statistics_.duplicate_fragments;
                    continue;
                }
                const auto destination_offset =
                    row.value() * output_stride_bytes_ +
                    (first_pgroup + pgroup) *
                        rfc4175_ycbcr_422_8_pgroup_bytes;
                const auto source_offset = data_offset +
                    pgroup * rfc4175_ycbcr_422_8_pgroup_bytes;
                copy_wire_pgroup_to_yuyv(
                    payload_bytes.subspan(
                        source_offset,
                        rfc4175_ycbcr_422_8_pgroup_bytes),
                    std::span<std::byte>{slot.frame_bytes}.subspan(
                        destination_offset,
                        rfc4175_ycbcr_422_8_pgroup_bytes));
                slot.received_pgroups[coverage_index] = 1U;
                ++slot.received_pgroup_count;
            }
            data_offset += header.length_bytes;
        }
    }

    void build_missing_regions(frame_slot& slot) noexcept {
        slot.missing_regions.clear();
        for (std::size_t row = 0; row < config_.format.height; ++row) {
            std::size_t pgroup = 0;
            while (pgroup < pgroups_per_row_) {
                const auto coverage_index = row * pgroups_per_row_ + pgroup;
                if (slot.received_pgroups[coverage_index] != 0U) {
                    ++pgroup;
                    continue;
                }
                const auto begin = pgroup;
                while (pgroup < pgroups_per_row_ &&
                    slot.received_pgroups[
                        row * pgroups_per_row_ + pgroup] == 0U) {
                    ++pgroup;
                }
                slot.missing_regions.push_back(
                    {static_cast<std::uint16_t>(row),
                     static_cast<std::uint16_t>(
                         begin * rfc4175_ycbcr_422_8_pgroup_pixels),
                     static_cast<std::uint16_t>(
                         (pgroup - begin) *
                         rfc4175_ycbcr_422_8_pgroup_pixels)});
            }
        }
    }

    [[nodiscard]] result<void> retire_frame(
        frame_slot& slot,
        const bool complete,
        const bool expired,
        const bool evicted,
        frame_sink& sink) noexcept {
        if (complete || config_.incomplete_policy ==
                incomplete_frame_policy::deliver_with_missing_regions) {
            if (!complete) {
                build_missing_regions(slot);
            } else {
                slot.missing_regions.clear();
            }
            const video::const_frame_view frame_view{
                slot.frame_bytes, output_stride_bytes_, config_.format};
            const received_video_frame received{
                frame_view,
                slot.timestamp,
                slot.ssrc,
                complete,
                slot.missing_regions};
            const auto delivered = sink.deliver(received);
            if (!delivered) {
                return delivered;
            }
            if (complete) {
                ++statistics_.frames_complete;
            } else {
                ++statistics_.frames_incomplete;
            }
        } else {
            ++statistics_.frames_dropped;
        }
        if (expired) {
            ++statistics_.frames_expired;
        }
        if (evicted) {
            ++statistics_.frames_evicted;
        }

        if (!retired_timestamp_initialized_ ||
            retired_timestamp_ssrc_ != slot.ssrc ||
            compare_serial_numbers(slot.timestamp, last_retired_timestamp_) ==
                serial_order::newer) {
            last_retired_timestamp_ = slot.timestamp;
            retired_timestamp_ssrc_ = slot.ssrc;
            retired_timestamp_initialized_ = true;
        }
        slot.active = false;
        return result<void>::success();
    }

    rfc4175_receiver_config config_{};
    std::vector<rfc4175_scan_line_header> scan_line_headers_;
    std::vector<sequence_tag> sequence_tags_;
    std::vector<frame_slot> frame_slots_;
    std::optional<std::uint32_t> learned_ssrc_;
    rfc4175_receiver_stats statistics_{};
    std::size_t output_stride_bytes_{0};
    std::size_t row_bytes_{0};
    std::size_t pgroups_per_row_{0};
    std::size_t total_pgroups_{0};
    std::uint32_t highest_sequence_number_{0};
    std::uint32_t last_retired_timestamp_{0};
    std::uint32_t retired_timestamp_ssrc_{0};
    bool sequence_initialized_{false};
    bool retired_timestamp_initialized_{false};
    bool processing_{false};
    bool configured_{false};
};

rfc4175_receiver::rfc4175_receiver()
    : implementation_(std::make_unique<implementation>()) {}

rfc4175_receiver::~rfc4175_receiver() = default;

rfc4175_receiver::rfc4175_receiver(rfc4175_receiver&& other) noexcept =
    default;

rfc4175_receiver& rfc4175_receiver::operator=(
    rfc4175_receiver&& other) noexcept = default;

result<void> rfc4175_receiver::configure(
    const rfc4175_receiver_config& config) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->configure(config);
}

result<void> rfc4175_receiver::reconfigure_stream(
    const video::video_stream_format& format) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->reconfigure_stream(format);
}

result<packet_disposition> rfc4175_receiver::receive_packet(
    const std::span<const std::byte> packet,
    const clock::time_point arrival_time,
    frame_sink& sink) noexcept {
    if (!implementation_) {
        return result<packet_disposition>::failure(
            make_error(error_code::not_open));
    }
    return implementation_->receive_packet(packet, arrival_time, sink);
}

result<void> rfc4175_receiver::expire_frames(
    const clock::time_point current_time,
    frame_sink& sink) noexcept {
    if (!implementation_) {
        return result<void>::failure(make_error(error_code::not_open));
    }
    return implementation_->expire_frames(current_time, sink);
}

rfc4175_receiver_stats rfc4175_receiver::statistics() const noexcept {
    if (!implementation_) {
        return {};
    }
    return implementation_->statistics();
}

} // namespace udp_rtp::rtp
