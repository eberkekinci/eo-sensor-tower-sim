#ifndef UDP_RTP_VIDEO_VIDEO_STREAM_FORMAT_HPP
#define UDP_RTP_VIDEO_VIDEO_STREAM_FORMAT_HPP

#include <cstddef>
#include <cstdint>
#include <optional>

#include "udp_rtp/common/result.hpp"

namespace udp_rtp::video {

struct rational_rate {
    std::uint32_t numerator{0};
    std::uint32_t denominator{1};
};

enum class pixel_format {
    yuyv_422_8
};

enum class scan_mode {
    progressive
};

enum class line_numbering_mode {
    zero_based_active_raster,
    explicit_first_active_line
};

enum class colorimetry {
    bt601_5,
    bt709_2,
    smpte240m
};

struct chroma_position {
    std::uint8_t cb{0};
    std::uint8_t cr{0};
};

struct video_stream_format {
    std::uint16_t width{0};
    std::uint16_t height{0};
    rational_rate frame_rate;
    pixel_format format{pixel_format::yuyv_422_8};
    scan_mode scanning{scan_mode::progressive};
    std::uint32_t rtp_clock_rate{90'000};
    line_numbering_mode line_numbering{
        line_numbering_mode::zero_based_active_raster};
    std::uint16_t first_active_line{0};
    std::optional<colorimetry> configured_colorimetry;
    std::optional<chroma_position> configured_chroma_position;
};

[[nodiscard]] result<void> validate_video_stream_format(
    const video_stream_format& format) noexcept;

[[nodiscard]] result<std::size_t> minimum_stride_bytes(
    const video_stream_format& format) noexcept;

[[nodiscard]] result<std::size_t> minimum_frame_buffer_bytes(
    const video_stream_format& format,
    std::size_t stride_bytes) noexcept;

} // namespace udp_rtp::video

#endif
