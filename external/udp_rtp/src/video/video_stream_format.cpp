#include "udp_rtp/video/frame.hpp"

#include <limits>

namespace udp_rtp::video {
namespace {

constexpr std::uint16_t rfc4175_max_coordinate = 32'767;

result<void> validate_chroma_position(
    const std::optional<chroma_position>& position) noexcept {
    if (position && (position->cb > 8 || position->cr > 8)) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    return result<void>::success();
}

result<void> validate_frame_storage(
    const video_stream_format& format,
    const std::size_t stride_bytes,
    const std::size_t buffer_bytes) noexcept {
    const auto required = minimum_frame_buffer_bytes(format, stride_bytes);
    if (!required) {
        return result<void>::failure(required.error_value());
    }
    if (buffer_bytes < required.value()) {
        return result<void>::failure(make_error(error_code::buffer_too_small));
    }
    return result<void>::success();
}

} // namespace

result<void> validate_video_stream_format(
    const video_stream_format& format) noexcept {
    if (format.width == 0 || format.height == 0 ||
        format.width > rfc4175_max_coordinate ||
        format.height > rfc4175_max_coordinate) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    if ((format.width % 2U) != 0U) {
        return result<void>::failure(
            make_error(error_code::unsupported_configuration));
    }
    if (format.frame_rate.numerator == 0 ||
        format.frame_rate.denominator == 0 ||
        format.rtp_clock_rate == 0) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    switch (format.format) {
    case pixel_format::yuyv_422_8:
        break;
    default:
        return result<void>::failure(
            make_error(error_code::unsupported_configuration));
    }
    switch (format.scanning) {
    case scan_mode::progressive:
        break;
    default:
        return result<void>::failure(
            make_error(error_code::unsupported_configuration));
    }
    switch (format.line_numbering) {
    case line_numbering_mode::zero_based_active_raster:
    case line_numbering_mode::explicit_first_active_line:
        break;
    default:
        return result<void>::failure(
            make_error(error_code::unsupported_configuration));
    }
    if (format.line_numbering ==
            line_numbering_mode::explicit_first_active_line &&
        static_cast<std::uint32_t>(format.first_active_line) +
                static_cast<std::uint32_t>(format.height) - 1U >
            rfc4175_max_coordinate) {
        return result<void>::failure(
            make_error(error_code::unsupported_configuration));
    }
    if (format.configured_colorimetry) {
        switch (*format.configured_colorimetry) {
        case colorimetry::bt601_5:
        case colorimetry::bt709_2:
        case colorimetry::smpte240m:
            break;
        default:
            return result<void>::failure(
                make_error(error_code::unsupported_configuration));
        }
    }
    return validate_chroma_position(format.configured_chroma_position);
}

result<std::size_t> minimum_stride_bytes(
    const video_stream_format& format) noexcept {
    const auto validation = validate_video_stream_format(format);
    if (!validation) {
        return result<std::size_t>::failure(validation.error_value());
    }
    return result<std::size_t>::success(
        static_cast<std::size_t>(format.width) * 2U);
}

result<std::size_t> minimum_frame_buffer_bytes(
    const video_stream_format& format,
    const std::size_t stride_bytes) noexcept {
    const auto minimum_stride = minimum_stride_bytes(format);
    if (!minimum_stride) {
        return result<std::size_t>::failure(minimum_stride.error_value());
    }
    if (stride_bytes < minimum_stride.value()) {
        return result<std::size_t>::failure(
            make_error(error_code::invalid_argument));
    }

    if (stride_bytes != 0 &&
        static_cast<std::size_t>(format.height) >
            std::numeric_limits<std::size_t>::max() / stride_bytes) {
        return result<std::size_t>::failure(
            make_error(error_code::arithmetic_overflow));
    }
    return result<std::size_t>::success(
        stride_bytes * static_cast<std::size_t>(format.height));
}

result<void> validate_frame_view(const const_frame_view& frame) noexcept {
    return validate_frame_storage(
        frame.format, frame.stride_bytes, frame.data.size());
}

result<void> validate_frame_view(const frame_view& frame) noexcept {
    return validate_frame_storage(
        frame.format, frame.stride_bytes, frame.data.size());
}

} // namespace udp_rtp::video
