#include "udp_rtp/video/test_pattern.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace udp_rtp::video {
namespace {

void pattern_pgroup(const std::size_t row, const std::size_t pgroup,
                    const std::span<std::byte> output) noexcept {
    const auto row_value = static_cast<std::uint8_t>(row & 0xffU);
    const auto pgroup_value = static_cast<std::uint8_t>(pgroup & 0xffU);
    output[0] = std::byte{static_cast<std::uint8_t>(row_value ^ 0x5aU)};
    output[1] = std::byte{static_cast<std::uint8_t>(pgroup_value + 0x13U)};
    output[2] = std::byte{static_cast<std::uint8_t>(row_value + pgroup_value)};
    output[3] = std::byte{static_cast<std::uint8_t>(pgroup_value ^ 0xa7U)};
}

} // namespace

result<void> generate_position_test_pattern(const frame_view& frame) noexcept {
    const auto validation = validate_frame_view(frame);
    if (!validation) {
        return validation;
    }

    const auto pgroups_per_row = static_cast<std::size_t>(frame.format.width) / 2U;
    for (std::size_t row = 0; row < frame.format.height; ++row) {
        auto destination = frame.data.subspan(row * frame.stride_bytes);
        for (std::size_t pgroup = 0; pgroup < pgroups_per_row; ++pgroup) {
            pattern_pgroup(row, pgroup, destination.subspan(pgroup * 4U, 4U));
        }
    }
    return result<void>::success();
}

result<bool> verify_position_test_pattern(const const_frame_view& frame) noexcept {
    const auto validation = validate_frame_view(frame);
    if (!validation) {
        return result<bool>::failure(validation.error_value());
    }

    const auto pgroups_per_row = static_cast<std::size_t>(frame.format.width) / 2U;
    for (std::size_t row = 0; row < frame.format.height; ++row) {
        const auto source = frame.data.subspan(row * frame.stride_bytes);
        for (std::size_t pgroup = 0; pgroup < pgroups_per_row; ++pgroup) {
            std::array<std::byte, 4> expected{};
            pattern_pgroup(row, pgroup, expected);
            const auto actual = source.subspan(pgroup * 4U, 4U);
            if (!std::equal(actual.begin(), actual.end(), expected.begin())) {
                return result<bool>::success(false);
            }
        }
    }
    return result<bool>::success(true);
}

} // namespace udp_rtp::video
