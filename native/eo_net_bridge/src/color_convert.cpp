#include "color_convert.hpp"

namespace eo_net {

void bgra_to_yuyv_color(
    const std::uint8_t* bgra, std::uint8_t* yuyv,
    const std::size_t width, const std::size_t height) noexcept {
    const std::size_t pairs_per_row = width / 2U;
    for (std::size_t row = 0; row < height; ++row) {
        const std::uint8_t* source = bgra + row * width * kBgraBytesPerPixel;
        std::uint8_t* destination = yuyv + row * width * 2U;
        for (std::size_t pair = 0; pair < pairs_per_row; ++pair) {
            const std::uint8_t blue0 = source[kOffsetBlue];
            const std::uint8_t green0 = source[kOffsetGreen];
            const std::uint8_t red0 = source[kOffsetRed];
            const std::uint8_t blue1 = source[kBgraBytesPerPixel + kOffsetBlue];
            const std::uint8_t green1 = source[kBgraBytesPerPixel + kOffsetGreen];
            const std::uint8_t red1 = source[kBgraBytesPerPixel + kOffsetRed];

            // Box-filter chroma over the pgroup: sum both pixels, then shift by
            // Q8 + 1 so the averaging costs no separate division.
            const int cb = ((kCbRed * (red0 + red1) + kCbGreen * (green0 + green1)
                             + kCbBlue * (blue0 + blue1)) >> (kQ8Shift + 1))
                           + kNeutralChroma;
            const int cr = ((kCrRed * (red0 + red1) + kCrGreen * (green0 + green1)
                             + kCrBlue * (blue0 + blue1)) >> (kQ8Shift + 1))
                           + kNeutralChroma;

            destination[0] = luma_from_bgr(blue0, green0, red0);
            destination[1] = clamp_u8(cb);
            destination[2] = luma_from_bgr(blue1, green1, red1);
            destination[3] = clamp_u8(cr);

            source += 2U * kBgraBytesPerPixel;
            destination += 4U;
        }
    }
}

void bgra_to_yuyv_mono(
    const std::uint8_t* bgra, std::uint8_t* yuyv,
    const std::size_t width, const std::size_t height) noexcept {
    const std::size_t pairs_per_row = width / 2U;
    for (std::size_t row = 0; row < height; ++row) {
        const std::uint8_t* source = bgra + row * width * kBgraBytesPerPixel;
        std::uint8_t* destination = yuyv + row * width * 2U;
        for (std::size_t pair = 0; pair < pairs_per_row; ++pair) {
            destination[0] = luma_from_bgr(source[kOffsetBlue], source[kOffsetGreen],
                                           source[kOffsetRed]);
            destination[1] = kNeutralChroma;
            destination[2] = luma_from_bgr(source[kBgraBytesPerPixel + kOffsetBlue],
                                           source[kBgraBytesPerPixel + kOffsetGreen],
                                           source[kBgraBytesPerPixel + kOffsetRed]);
            destination[3] = kNeutralChroma;
            source += 2U * kBgraBytesPerPixel;
            destination += 4U;
        }
    }
}

void gray8_to_yuyv(
    const std::uint8_t* gray, std::uint8_t* yuyv,
    const std::size_t width, const std::size_t height) noexcept {
    const std::size_t pixels = width * height;
    for (std::size_t index = 0; index < pixels; index += 2U) {
        yuyv[index * 2U + 0U] = gray[index];
        yuyv[index * 2U + 1U] = kNeutralChroma;
        yuyv[index * 2U + 2U] = gray[index + 1U];
        yuyv[index * 2U + 3U] = kNeutralChroma;
    }
}

} // namespace eo_net
