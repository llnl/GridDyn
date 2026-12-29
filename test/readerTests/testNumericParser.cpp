/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "utilities/NumericParser.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>
#include <limits>
#include <string_view>

namespace griddyn {

TEST(NumericParserTests, AcceptsFiniteRealSyntax)
{
    struct Case {
        std::string_view token;
        double value;
    };
    const std::array cases{Case{"25.", 25.0},
                           Case{" \t+25.\r\n", 25.0},
                           Case{"+.5", 0.5},
                           Case{"-1.25E+3", -1250.0},
                           Case{"-0x1.8p+2", -6.0},
                           Case{"5e-324", std::numeric_limits<double>::denorm_min()}};
    for (const auto& [token, value] : cases) {
        SCOPED_TRACE(token);
        const auto parsed = parseRealToken(token);
        ASSERT_TRUE(parsed);
        EXPECT_EQ(parsed.value, value);
    }
    const auto zero = parseRealToken("-0.");
    ASSERT_TRUE(zero);
    EXPECT_TRUE(std::signbit(zero.value));
}

TEST(NumericParserTests, DistinguishesRealConversionErrors)
{
    using Error = NumericParseError;
    struct Case {
        std::string_view token;
        Error error;
    };
    const std::array cases{Case{"", Error::EMPTY},
                           Case{" \t", Error::EMPTY},
                           Case{"12junk", Error::INVALID},
                           Case{"1e", Error::INVALID},
                           Case{"1D-3", Error::INVALID},
                           Case{"+-1", Error::INVALID},
                           Case{"+ 1", Error::INVALID},
                           Case{std::string_view{"12\0junk", 7}, Error::INVALID},
                           Case{"+1e999", Error::OUT_OF_RANGE},
                           Case{"1e-999", Error::OUT_OF_RANGE},
                           Case{"nan", Error::NONFINITE},
                           Case{"-inf", Error::NONFINITE}};
    for (const auto& [token, error] : cases) {
        SCOPED_TRACE(token);
        const auto parsed = parseRealToken(token);
        EXPECT_FALSE(parsed);
        EXPECT_EQ(parsed.error, error);
        EXPECT_EQ(parsed.valueOr(-777.0), -777.0);
    }
}

TEST(NumericParserTests, PreservesIntegerPrecisionAndChecksRange)
{
    const auto maximum = parseIntegerToken<std::uint64_t>("18446744073709551615");
    ASSERT_TRUE(maximum);
    EXPECT_EQ(maximum.value, std::numeric_limits<std::uint64_t>::max());
    EXPECT_EQ(parseIntegerToken<std::uint64_t>("18446744073709551616").error,
              NumericParseError::OUT_OF_RANGE);
    EXPECT_EQ(parseIntegerToken<unsigned>("-1").error, NumericParseError::INVALID);
    EXPECT_EQ(parseIntegerToken<int>("12.0").error, NumericParseError::INVALID);
    EXPECT_EQ(parseIntegerToken<int>("12junk").error, NumericParseError::INVALID);
    EXPECT_EQ(parseIntegerToken<int>("+12").error, NumericParseError::INVALID);

    const auto truncated = truncateToInteger<int>(-12.75);
    ASSERT_TRUE(truncated);
    EXPECT_EQ(truncated.value, -12);
    EXPECT_EQ(truncateToInteger<std::int64_t>(0x1p63).error, NumericParseError::OUT_OF_RANGE);
    const auto minimum = truncateToInteger<std::int64_t>(-0x1p63);
    ASSERT_TRUE(minimum);
    EXPECT_EQ(minimum.value, std::numeric_limits<std::int64_t>::min());
    EXPECT_EQ(truncateToInteger<std::uint64_t>(0x1p64).error, NumericParseError::OUT_OF_RANGE);
    EXPECT_EQ(truncateToInteger<int>(std::numeric_limits<double>::infinity()).error,
              NumericParseError::NONFINITE);
}

TEST(NumericParserTests, ConvertsWholeRealValuesWithoutTruncation)
{
    const auto whole = exactInteger<int>(-12.0);
    ASSERT_TRUE(whole);
    EXPECT_EQ(whole.value, -12);
    EXPECT_EQ(exactInteger<unsigned>(0.0).valueOr(1), 0U);
    EXPECT_EQ(exactInteger<int>(12.5).error, NumericParseError::INVALID);
    EXPECT_EQ(exactInteger<int>(-0.5).error, NumericParseError::INVALID);
    EXPECT_EQ(exactInteger<int>(1e40).error, NumericParseError::OUT_OF_RANGE);
    EXPECT_EQ(exactInteger<int>(std::numeric_limits<double>::quiet_NaN()).error,
              NumericParseError::NONFINITE);
}

TEST(NumericParserTests, ParsesCompletePaddedIntegerFields)
{
    using Error = NumericParseError;
    EXPECT_EQ(parseIntegerField<unsigned>("  +003\t").valueOr(0), 3U);
    EXPECT_EQ(parseIntegerField<int>(" -3 ").valueOr(0), -3);
    EXPECT_EQ(parseIntegerField<int>("  ").error, Error::EMPTY);
    EXPECT_EQ(parseIntegerField<int>("+-3").error, Error::INVALID);
    EXPECT_EQ(parseIntegerField<int>("+ 3").error, Error::INVALID);
    EXPECT_EQ(parseIntegerField<int>("3x").error, Error::INVALID);
    EXPECT_EQ(parseIntegerField<std::uint64_t>(" 18446744073709551616 ").error,
              Error::OUT_OF_RANGE);
}
}  // namespace griddyn
