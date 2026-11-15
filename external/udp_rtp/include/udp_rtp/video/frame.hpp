#ifndef UDP_RTP_VIDEO_FRAME_HPP
#define UDP_RTP_VIDEO_FRAME_HPP

#include <cstddef>
#include <span>

#include "udp_rtp/video/video_stream_format.hpp"

namespace udp_rtp::video {

struct const_frame_view {
    std::span<const std::byte> data;
    std::size_t stride_bytes{0};
    video_stream_format format;
};

struct frame_view {
    std::span<std::byte> data;
    std::size_t stride_bytes{0};
    video_stream_format format;
};

[[nodiscard]] result<void> validate_frame_view(
    const const_frame_view& frame) noexcept;

[[nodiscard]] result<void> validate_frame_view(
    const frame_view& frame) noexcept;

} // namespace udp_rtp::video

#endif
