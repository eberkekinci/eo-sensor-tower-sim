#ifndef UDP_RTP_TESTS_RFC4175_PACKETIZER_TESTS_HPP
#define UDP_RTP_TESTS_RFC4175_PACKETIZER_TESTS_HPP

#include <span>

#include "test_support.hpp"

namespace udp_rtp::tests {

[[nodiscard]] std::span<const test_case>
rfc4175_packetizer_test_cases() noexcept;

} // namespace udp_rtp::tests

#endif
