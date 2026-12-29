/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <charconv>
#include <cmath>
#include <concepts>
#include <limits>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace griddyn {
/// The result of converting a complete numeric field, before format-specific validation.
enum class NumericParseError { NONE, EMPTY, INVALID, OUT_OF_RANGE, NONFINITE };

/** Value and status returned by a numeric parse or conversion.
 * @tparam Value Type of the converted value.
 */
template<class Value>
struct NumericParseResult {
    Value value{};  //!< Converted value when the conversion succeeds.
    NumericParseError error = NumericParseError::NONE;  //!< Status of the conversion.

    /// Return whether the conversion succeeded.
    [[nodiscard]] explicit operator bool() const noexcept
    {
        return error == NumericParseError::NONE;
    }
    /** Get the converted value with a caller-provided fallback.
     * @param[in] fallback Value to use if the conversion failed.
     * @return The converted value on success, or fallback on failure.
     */
    [[nodiscard]] Value valueOr(Value fallback) const noexcept { return *this ? value : fallback; }
};

/// Parse a decimal integer token with the sign and whitespace rules of std::from_chars.
template<std::integral Integer>
[[nodiscard]] NumericParseResult<Integer> parseIntegerToken(std::string_view token)
{
    if (token.empty()) {
        return {.error = NumericParseError::EMPTY};
    }
    Integer value{};
    const auto* end = token.data() + token.size();
    const auto result = std::from_chars(token.data(), end, value);
    if (result.ptr != end || result.ec == std::errc::invalid_argument) {
        return {.error = NumericParseError::INVALID};
    }
    if (result.ec == std::errc::result_out_of_range) {
        return {.error = NumericParseError::OUT_OF_RANGE};
    }
    return {.value = value};
}

/// Parse a complete decimal integer field with outer whitespace and an optional leading plus.
template<std::integral Integer>
[[nodiscard]] NumericParseResult<Integer> parseIntegerField(std::string_view field)
{
    constexpr std::string_view whitespace = " \t\r\n\f\v";
    const auto first = field.find_first_not_of(whitespace);
    if (first == std::string_view::npos) {
        return {.error = NumericParseError::EMPTY};
    }
    field = field.substr(first, field.find_last_not_of(whitespace) - first + 1);
    if (field.starts_with('+')) {
        field.remove_prefix(1);
        if (field.empty() || field.starts_with('-')) {
            return {.error = NumericParseError::INVALID};
        }
    }
    return parseIntegerToken<Integer>(field);
}

/// Parse a finite real token in the C locale, allowing outer whitespace and a leading sign.
[[nodiscard]] NumericParseResult<double> parseRealToken(std::string_view token);

/// Preserve truncation toward zero for fields that allow real syntax for integer values.
template<std::integral Integer>
[[nodiscard]] NumericParseResult<Integer> truncateToInteger(double value)
{
    if (!std::isfinite(value)) {
        return {.error = NumericParseError::NONFINITE};
    }
    const double truncated = std::trunc(value);
    // An exclusive power-of-two upper bound avoids rounding up the largest 64-bit integer.
    const double upper = std::ldexp(1.0, std::numeric_limits<Integer>::digits);
    const double lower = std::is_signed_v<Integer> ? -upper : 0.0;
    if (truncated < lower || truncated >= upper) {
        return {.error = NumericParseError::OUT_OF_RANGE};
    }
    return {.value = static_cast<Integer>(truncated)};
}

/// Convert an already parsed real value to an integer without truncation.
template<std::integral Integer>
[[nodiscard]] NumericParseResult<Integer> exactInteger(double value)
{
    const auto result = truncateToInteger<Integer>(value);
    if (result && static_cast<double>(result.value) != value) {
        return {.error = NumericParseError::INVALID};
    }
    return result;
}
}  // namespace griddyn
