// BGRA / GRAY8 -> YUYV 4:2:2 conversion for the RFC 4175 wire format.
//
// `external/udp_rtp` supports exactly one pixel format,
// `yuyv_422_8` (`video/video_stream_format.hpp`), while Webots hands us BGRA8.
// The conversion therefore has to happen somewhere; it happens here, in C++,
// so that one GIL-released ctypes call covers convert + packetize + send.
//
// Colorimetry is ITU-R BT.601 at FULL range, in Q8 fixed point. That choice is
// not arbitrary: the luma row is *identical* to the project's frozen
// application-level grayscale constants in
// `src/eo_acquisition/imaging.py`
//
//     Y = (77*R + 150*G + 29*B) >> 8
//
// so the luma a tracker reads from Camera 1's colour stream is on exactly the
// same scale as the luma of the Camera 2 and 3 monochrome streams. Using
// limited-range BT.601 here would put the three cameras on two different scales
// for no benefit. The SDP declares `bt601_5` accordingly.
#ifndef EO_NET_BRIDGE_COLOR_CONVERT_HPP
#define EO_NET_BRIDGE_COLOR_CONVERT_HPP

#include <cstddef>
#include <cstdint>

namespace eo_net {

// Q8 BT.601 full-range coefficients. Each row sums exactly to 256 / 0 / 0, so
// the conversion is exact at the black and white points.
inline constexpr int kLumaRed = 77;      // 0.299
inline constexpr int kLumaGreen = 150;   // 0.587
inline constexpr int kLumaBlue = 29;     // 0.114  -> 77 + 150 + 29 = 256
inline constexpr int kCbRed = -43;       // -0.169
inline constexpr int kCbGreen = -85;     // -0.331
inline constexpr int kCbBlue = 128;      //  0.500 -> -43 - 85 + 128 = 0
inline constexpr int kCrRed = 128;       //  0.500
inline constexpr int kCrGreen = -107;    // -0.419
inline constexpr int kCrBlue = -21;      // -0.081 -> 128 - 107 - 21 = 0
inline constexpr int kQ8Shift = 8;
inline constexpr std::uint8_t kNeutralChroma = 128;

// Webots BGRA byte offsets. Verified in
// /usr/local/webots/lib/controller/python/controller/camera.py: imageGetRed
// reads +2 and imageGetBlue reads +0. Reading this buffer as RGBA swaps R and B
// and still produces a plausible-looking image while being wrong at every
// pixel, which is why the ordering is named here rather than inlined.
inline constexpr std::size_t kOffsetBlue = 0;
inline constexpr std::size_t kOffsetGreen = 1;
inline constexpr std::size_t kOffsetRed = 2;
inline constexpr std::size_t kBgraBytesPerPixel = 4;

[[nodiscard]] inline std::uint8_t clamp_u8(const int value) noexcept {
    if (value < 0) {
        return 0;
    }
    if (value > 255) {
        return 255;
    }
    return static_cast<std::uint8_t>(value);
}

// Bit-exact with `eo_acquisition.imaging.bgra_to_gray8_python`. Inputs are
// bytes, so the numerator cannot be negative and no rounding question arises.
[[nodiscard]] inline std::uint8_t luma_from_bgr(
    const std::uint8_t blue,
    const std::uint8_t green,
    const std::uint8_t red) noexcept {
    return static_cast<std::uint8_t>(
        (kLumaRed * red + kLumaGreen * green + kLumaBlue * blue) >> kQ8Shift);
}

// All four converters write `width * height * 2` bytes of tightly packed YUYV
// (memory order Y0 Cb Y1 Cr) and require an even width, because one 4:2:2
// pgroup covers exactly two pixels and RFC 4175 never splits one.
//
// Chroma is box-filtered across the two pixels of each pgroup rather than
// point-sampled from the left pixel. Averaging halves chroma noise for no extra
// cost, and the SDP omits an explicit chroma position rather than declaring a
// co-sited one it does not implement.
void bgra_to_yuyv_color(
    const std::uint8_t* bgra, std::uint8_t* yuyv,
    std::size_t width, std::size_t height) noexcept;

// Frozen project grayscale on the luma plane, neutral chroma. This is what
// makes Cameras 2 and 3 monochrome on a wire format with no mono variant.
void bgra_to_yuyv_mono(
    const std::uint8_t* bgra, std::uint8_t* yuyv,
    std::size_t width, std::size_t height) noexcept;

void gray8_to_yuyv(
    const std::uint8_t* gray, std::uint8_t* yuyv,
    std::size_t width, std::size_t height) noexcept;

} // namespace eo_net

#endif
