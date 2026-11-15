#ifndef UDP_RTP_COMMON_RESULT_HPP
#define UDP_RTP_COMMON_RESULT_HPP

#include <cassert>
#include <type_traits>
#include <utility>
#include <variant>

#include "udp_rtp/common/error.hpp"

namespace udp_rtp {

template <typename value_type>
class result {
public:
    [[nodiscard]] static result success(value_type value)
        noexcept(std::is_nothrow_move_constructible_v<value_type>) {
        return result(std::move(value));
    }

    [[nodiscard]] static constexpr result failure(error error_value) noexcept {
        return result(error_value);
    }

    [[nodiscard]] bool has_value() const noexcept {
        return std::holds_alternative<value_type>(storage_);
    }

    [[nodiscard]] explicit operator bool() const noexcept {
        return has_value();
    }

    [[nodiscard]] value_type& value() & noexcept {
        assert(has_value());
        return *std::get_if<value_type>(&storage_);
    }

    [[nodiscard]] const value_type& value() const& noexcept {
        assert(has_value());
        return *std::get_if<value_type>(&storage_);
    }

    [[nodiscard]] value_type&& value() && noexcept {
        assert(has_value());
        return std::move(*std::get_if<value_type>(&storage_));
    }

    [[nodiscard]] error error_value() const noexcept {
        if (const auto* stored_error = std::get_if<error>(&storage_)) {
            return *stored_error;
        }
        return {};
    }

private:
    explicit result(value_type value)
        noexcept(std::is_nothrow_move_constructible_v<value_type>)
        : storage_(std::in_place_type<value_type>, std::move(value)) {}

    explicit constexpr result(error error_value) noexcept
        : storage_(std::in_place_type<error>, error_value) {}

    std::variant<value_type, error> storage_;
};

template <>
class result<void> {
public:
    [[nodiscard]] static constexpr result success() noexcept {
        return result(error{});
    }

    [[nodiscard]] static constexpr result failure(error error_value) noexcept {
        return result(error_value);
    }

    [[nodiscard]] constexpr bool has_value() const noexcept {
        return error_.succeeded();
    }

    [[nodiscard]] constexpr explicit operator bool() const noexcept {
        return has_value();
    }

    [[nodiscard]] constexpr error error_value() const noexcept {
        return error_;
    }

private:
    explicit constexpr result(error error_value) noexcept : error_(error_value) {}

    error error_;
};

} // namespace udp_rtp

#endif
