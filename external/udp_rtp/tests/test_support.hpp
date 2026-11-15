#ifndef UDP_RTP_TESTS_TEST_SUPPORT_HPP
#define UDP_RTP_TESTS_TEST_SUPPORT_HPP

#include <cstddef>
#include <iostream>
#include <source_location>
#include <span>
#include <string_view>

#include "udp_rtp/common/error.hpp"

namespace udp_rtp::tests {

class test_context {
public:
    void expect_true(
        const bool condition,
        const std::string_view description,
        const std::source_location location =
            std::source_location::current()) noexcept {
        ++assertion_count_;
        if (!condition) {
            record_failure(description, location);
        }
    }

    template <typename actual_type, typename expected_type>
    void expect_equal(
        const actual_type& actual,
        const expected_type& expected,
        const std::string_view description,
        const std::source_location location =
            std::source_location::current()) noexcept {
        expect_true(actual == expected, description, location);
    }

    void expect_bytes_equal(
        const std::span<const std::byte> actual,
        const std::span<const std::byte> expected,
        const std::string_view description,
        const std::source_location location =
            std::source_location::current()) noexcept {
        ++assertion_count_;
        if (actual.size() != expected.size()) {
            record_failure(description, location, "byte span sizes differ");
            return;
        }
        for (std::size_t index = 0; index < actual.size(); ++index) {
            if (actual[index] != expected[index]) {
                record_failure(description, location, "byte spans differ");
                return;
            }
        }
    }

    void expect_error(
        const error actual,
        const error_code expected,
        const std::string_view description,
        const std::source_location location =
            std::source_location::current()) noexcept {
        expect_equal(actual.code, expected, description, location);
    }

    [[nodiscard]] std::size_t assertion_count() const noexcept {
        return assertion_count_;
    }

    [[nodiscard]] std::size_t failure_count() const noexcept {
        return failure_count_;
    }

private:
    void record_failure(
        const std::string_view description,
        const std::source_location location,
        const std::string_view detail = {}) noexcept {
        ++failure_count_;
        std::cerr << location.file_name() << ':' << location.line()
                  << ": expectation failed: " << description;
        if (!detail.empty()) {
            std::cerr << " (" << detail << ')';
        }
        std::cerr << '\n';
    }

    std::size_t assertion_count_{0};
    std::size_t failure_count_{0};
};

using test_function = void (*)(test_context&);

struct test_case {
    std::string_view name;
    test_function function;
};

inline int run_tests(const std::span<const test_case> tests) {
    test_context context;
    for (const auto& test : tests) {
        const auto failures_before = context.failure_count();
        test.function(context);
        if (context.failure_count() == failures_before) {
            std::cout << "[pass] " << test.name << '\n';
        } else {
            std::cout << "[fail] " << test.name << '\n';
        }
    }

    std::cout << context.assertion_count() << " assertions, "
              << context.failure_count() << " failures\n";
    return context.failure_count() == 0 ? 0 : 1;
}

} // namespace udp_rtp::tests

#endif
