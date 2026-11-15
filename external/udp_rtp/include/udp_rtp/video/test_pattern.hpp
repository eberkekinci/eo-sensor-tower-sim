#ifndef UDP_RTP_VIDEO_TEST_PATTERN_HPP
#define UDP_RTP_VIDEO_TEST_PATTERN_HPP

#include "udp_rtp/video/frame.hpp"

namespace udp_rtp::video {

// Fills the active YUYV pixels with a deterministic value for each pgroup
// position. Row padding, if present, is left unchanged.
[[nodiscard]] result<void> generate_position_test_pattern(
    const frame_view& frame) noexcept;

// Verifies the active pixels against generate_position_test_pattern. Padding is
// intentionally ignored so callers may use a stride larger than width * 2.
[[nodiscard]] result<bool> verify_position_test_pattern(
    const const_frame_view& frame) noexcept;

} // namespace udp_rtp::video

#endif
