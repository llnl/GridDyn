/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace fmi_detail {
/// Convert a scalar to a narrower or different type, throwing std::out_of_range when the value
/// cannot be represented exactly in the target type.
/// @param value the value to convert
/// @param name a description of the value used in the exception message
/// @return the converted value
template<class To, class From>
To checkedNumericCast(From value, std::string_view name)
{
    constexpr bool narrowsFloat = std::is_floating_point_v<From> &&
        (std::numeric_limits<To>::max_exponent < std::numeric_limits<From>::max_exponent);
    const auto fail = [&] {
        throw std::out_of_range("FMI value out of range for " + std::string(name));
    };
    if constexpr (std::is_same_v<To, bool>) {
        if (value != From{0} && value != From{1}) {
            fail();
        }
    } else if constexpr (std::is_integral_v<To> && std::is_integral_v<From>) {
        using Source = std::conditional_t<std::is_signed_v<From>, std::intmax_t, std::uintmax_t>;
        if (std::cmp_less(static_cast<Source>(value),
                          static_cast<std::intmax_t>(std::numeric_limits<To>::lowest())) ||
            std::cmp_greater(static_cast<Source>(value),
                             static_cast<std::uintmax_t>(std::numeric_limits<To>::max()))) {
            fail();
        }
    } else if constexpr (std::is_integral_v<To>) {
        // The exclusive upper bound is exact even when To::max rounds up in From.
        constexpr auto upper =
            static_cast<From>(std::uintmax_t{1} << (std::numeric_limits<To>::digits - 1)) * From{2};
        constexpr auto lower = std::is_signed_v<To> ? -upper : From{0};
        if (!(value >= lower && value < upper) || std::trunc(value) != value) {
            fail();
        }
    } else if constexpr (narrowsFloat) {
        constexpr auto limit = static_cast<From>(std::numeric_limits<To>::max());
        if ((value < -limit || value > limit) && std::isfinite(value)) {
            fail();
        }
    }
    return static_cast<To>(value);
}
}  // namespace fmi_detail
