#ifndef UDP_RTP_SDP_SDP_HPP
#define UDP_RTP_SDP_SDP_HPP

#include <cstdint>
#include <string>
#include <string_view>

#include "udp_rtp/common/result.hpp"
#include "udp_rtp/video/video_stream_format.hpp"

namespace udp_rtp::sdp {

struct session_description {
    std::uint16_t media_port{0};
    // RFC 3551 reserves 0 through 95; this subset uses dynamic payload types.
    std::uint8_t payload_type{96};
    video::video_stream_format format;
};

// Produces the project's single-video-media RFC 8866/RFC 4175 subset. The
// returned description contains no transport-specific or proprietary fields.
[[nodiscard]] result<std::string> generate(
    const session_description& description);

// Parses only the subset emitted above. Unknown SDP attributes and unknown
// fmtp parameters are ignored; duplicate required values and unsupported
// profile values are rejected.
[[nodiscard]] result<session_description> parse(std::string_view text) noexcept;

} // namespace udp_rtp::sdp

#endif
