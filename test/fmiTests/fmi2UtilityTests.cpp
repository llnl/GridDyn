/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Unit tests for the FMI 2 numeric conversion helper and the FMI unit mapping utilities.

#include "fmi/fmi_import/fmiNumericCast.h"
#include "fmi/fmi_import/fmiUnits.h"
#include "units/unit_definitions.hpp"
#include <cstdint>
#include <gtest/gtest.h>
#include <stdexcept>
#include <vector>

TEST(FmiNumericCast, AcceptsValuesInRangeAndRejectsOverflow)
{
    EXPECT_EQ(fmi_detail::checkedNumericCast<std::int32_t>(std::int64_t{5}, "value"), 5);
    EXPECT_EQ(fmi_detail::checkedNumericCast<std::uint8_t>(255, "value"), 255);
    EXPECT_THROW(fmi_detail::checkedNumericCast<std::uint8_t>(-1, "value"), std::out_of_range);
    EXPECT_THROW(fmi_detail::checkedNumericCast<std::int32_t>(std::int64_t{1} << 40, "value"),
                 std::out_of_range);
}

TEST(FmiNumericCast, BooleanAcceptsOnlyZeroAndOne)
{
    EXPECT_TRUE(fmi_detail::checkedNumericCast<bool>(1, "flag"));
    EXPECT_FALSE(fmi_detail::checkedNumericCast<bool>(0, "flag"));
    EXPECT_THROW(fmi_detail::checkedNumericCast<bool>(2, "flag"), std::out_of_range);
    EXPECT_THROW(fmi_detail::checkedNumericCast<bool>(0.5, "flag"), std::out_of_range);
}

TEST(FmiNumericCast, IntegerTargetsRequireWholeInRangeValues)
{
    EXPECT_EQ(fmi_detail::checkedNumericCast<int>(3.0, "count"), 3);
    EXPECT_THROW(fmi_detail::checkedNumericCast<int>(2.5, "count"), std::out_of_range);
    EXPECT_THROW(fmi_detail::checkedNumericCast<int>(3.0e10, "count"), std::out_of_range);
}

TEST(FmiNumericCast, FloatTargetRejectsFiniteOverflow)
{
    EXPECT_FLOAT_EQ(fmi_detail::checkedNumericCast<float>(1.0e30, "value"), 1.0e30F);
    EXPECT_THROW(fmi_detail::checkedNumericCast<float>(1.0e39, "value"), std::out_of_range);
}

TEST(FmiUnits, BuildsBaseUnitFromExponents)
{
    FmiUnit velocity;
    velocity.name = "velocity";
    velocity.baseUnits = {UnitDef{"m", 1.0}, UnitDef{"s", -1.0}};
    EXPECT_NO_THROW(velocity.buildBaseUnit());
    EXPECT_EQ(velocity.unitValue, units::precise::m / units::precise::s);
}

TEST(FmiUnits, RejectsUnknownBaseUnitAndFractionalExponent)
{
    FmiUnit unknown;
    unknown.name = "unknown";
    unknown.baseUnits = {UnitDef{"furlong", 1.0}};
    EXPECT_THROW(unknown.buildBaseUnit(), std::invalid_argument);

    FmiUnit fractional;
    fractional.name = "fractional";
    fractional.baseUnits = {UnitDef{"m", 0.5}};
    EXPECT_THROW(fractional.buildBaseUnit(), std::invalid_argument);
}

TEST(FmiUnits, MappingConvertsAffinelyAndRoundTrips)
{
    FmiUnitMapping mapping{.unit = "K", .factor = 2.0, .offset = 3.0};
    EXPECT_DOUBLE_EQ(mapping.toInterface(4.0), 11.0);
    EXPECT_DOUBLE_EQ(mapping.toModel(11.0), 4.0);
}

TEST(FmiUnits, InUnitsConvertsBetweenScaledUnits)
{
    const FmiUnitMapping kilometers{.unit = "km", .factor = 1.0, .offset = 0.0};
    const auto meters = kilometers.inUnits("m");
    EXPECT_EQ(meters.unit, "m");
    EXPECT_DOUBLE_EQ(meters.factor, 1000.0);
    EXPECT_DOUBLE_EQ(meters.offset, 0.0);
}

TEST(FmiUnits, InUnitsRejectsIncompatibleUnits)
{
    const FmiUnitMapping meters{.unit = "m", .factor = 1.0, .offset = 0.0};
    EXPECT_THROW(static_cast<void>(meters.inUnits("s")), std::invalid_argument);
}

TEST(FmiUnits, ResolvesDefinedUnitsAgainstTheirDefinition)
{
    FmiUnit kilometer;
    kilometer.name = "kilometer";
    kilometer.factor = 1000.0;
    kilometer.baseUnits = {UnitDef{"m", 1.0}};
    kilometer.buildBaseUnit();
    kilometer.hasBaseUnit = true;
    const std::vector<FmiUnit> definitions{kilometer};

    const auto mapping = resolveFmiUnit("kilometer", false, definitions);
    EXPECT_DOUBLE_EQ(mapping.factor, 1000.0);
    EXPECT_DOUBLE_EQ(mapping.offset, 0.0);
}

TEST(FmiUnits, RelativeQuantitiesDropTheOffset)
{
    FmiUnit celsius;
    celsius.name = "degC";
    celsius.factor = 1.0;
    celsius.offset = 273.15;
    celsius.baseUnits = {UnitDef{"K", 1.0}};
    celsius.buildBaseUnit();
    celsius.hasBaseUnit = true;
    const std::vector<FmiUnit> definitions{celsius};

    const auto absolute = resolveFmiUnit("degC", false, definitions);
    EXPECT_DOUBLE_EQ(absolute.offset, 273.15);
    const auto relative = resolveFmiUnit("degC", true, definitions);
    EXPECT_DOUBLE_EQ(relative.offset, 0.0);
}

TEST(FmiUnits, UnknownNamesKeepTheirIdentity)
{
    const std::vector<FmiUnit> none;
    const auto empty = resolveFmiUnit("", false, none);
    EXPECT_TRUE(empty.unit.empty());
    EXPECT_DOUBLE_EQ(empty.factor, 1.0);

    const auto widgets = resolveFmiUnit("widgets", false, none);
    EXPECT_EQ(widgets.unit, "widgets");
    EXPECT_DOUBLE_EQ(widgets.factor, 1.0);
    EXPECT_DOUBLE_EQ(widgets.offset, 0.0);
}
