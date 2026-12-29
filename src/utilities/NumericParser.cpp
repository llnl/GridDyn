/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "NumericParser.hpp"

#include <cerrno>
#include <cstdlib>
#include <locale.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#ifdef __APPLE__
#    include <xlocale.h>
#endif

namespace griddyn {
namespace {
    constexpr std::string_view whitespace = " \t\r\n\f\v";

    NumericParseResult<double> parseWithCLocale(std::string_view token)
    {
#ifdef _WIN32
        using Locale = std::unique_ptr<std::remove_pointer_t<_locale_t>, decltype(&_free_locale)>;
        static const Locale locale(_create_locale(LC_NUMERIC, "C"), &_free_locale);
#else
        using Locale = std::unique_ptr<std::remove_pointer_t<locale_t>, decltype(&freelocale)>;
        static const Locale locale(newlocale(LC_NUMERIC_MASK, "C", nullptr), &freelocale);
#endif
        if (!locale) {
            throw std::runtime_error("unable to create the C numeric locale");
        }

        const std::string text{token};
        char* end = nullptr;
        errno = 0;
#ifdef _WIN32
        const double value = _strtod_l(text.c_str(), &end, locale.get());
#else
        const double value = strtod_l(text.c_str(), &end, locale.get());
#endif
        if (end != text.c_str() + text.size()) {
            return {.error = NumericParseError::INVALID};
        }
        // C libraries can report ERANGE for a representable subnormal result.
        if (errno == ERANGE && (value == 0.0 || !std::isfinite(value))) {
            return {.error = NumericParseError::OUT_OF_RANGE};
        }
        return {.value = value};
    }

    template<class Real>
    NumericParseResult<double> parseDecimal(std::string_view token)
    {
        const auto* end = token.data() + token.size();
        // Older libc++ releases expose only the integer from_chars overloads.
        if constexpr (requires(Real& value) { std::from_chars(token.data(), end, value); }) {
            Real value{};
            const auto result = std::from_chars(token.data(), end, value);
            if (result.ptr != end || result.ec == std::errc::invalid_argument) {
                return {.error = NumericParseError::INVALID};
            }
            if (result.ec == std::errc::result_out_of_range) {
                return {.error = NumericParseError::OUT_OF_RANGE};
            }
            return {.value = value};
        } else {
            return parseWithCLocale(token);
        }
    }
}  // namespace

NumericParseResult<double> parseRealToken(std::string_view token)
{
    const auto first = token.find_first_not_of(whitespace);
    if (first == std::string_view::npos) {
        return {.error = NumericParseError::EMPTY};
    }
    token = token.substr(first, token.find_last_not_of(whitespace) - first + 1);
    if (token.starts_with('+')) {
        token.remove_prefix(1);
        if (token.empty() || token.find_first_of("+- \t\r\n\f\v") == 0) {
            return {.error = NumericParseError::INVALID};
        }
    }

    // Keep accepting hexadecimal floats in fields that previously used strtod or stod.
    const auto magnitude = token.starts_with('-') ? token.substr(1) : token;
    const auto result = (magnitude.starts_with("0x") || magnitude.starts_with("0X")) ?
        parseWithCLocale(token) :
        parseDecimal<double>(token);
    if (result && !std::isfinite(result.value)) {
        return {.error = NumericParseError::NONFINITE};
    }
    return result;
}
}  // namespace griddyn
