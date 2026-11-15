#ifndef UDP_RTP_TESTS_UDP_DIAGNOSTIC_TESTS_HPP
#define UDP_RTP_TESTS_UDP_DIAGNOSTIC_TESTS_HPP

#include <span>

#include "test_support.hpp"

namespace udp_rtp::tests {

[[nodiscard]] std::span<const test_case> udp_diagnostic_test_cases() noexcept;

} // namespace udp_rtp::tests

#endif
