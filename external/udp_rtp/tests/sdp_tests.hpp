#ifndef UDP_RTP_TESTS_SDP_TESTS_HPP
#define UDP_RTP_TESTS_SDP_TESTS_HPP

#include <span>

#include "test_support.hpp"

namespace udp_rtp::tests {

[[nodiscard]] std::span<const test_case> sdp_test_cases() noexcept;

} // namespace udp_rtp::tests

#endif
