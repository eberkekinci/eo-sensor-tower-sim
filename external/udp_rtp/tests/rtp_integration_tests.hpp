#ifndef UDP_RTP_TESTS_RTP_INTEGRATION_TESTS_HPP
#define UDP_RTP_TESTS_RTP_INTEGRATION_TESTS_HPP

#include <span>

#include "test_support.hpp"

namespace udp_rtp::tests {

[[nodiscard]] std::span<const test_case> rtp_integration_test_cases() noexcept;

} // namespace udp_rtp::tests

#endif
