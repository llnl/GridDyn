/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "units/units_decl.hpp"
#include <string>
#include <string_view>
#include <vector>

/// A named unit component with the multiplicative and additive coefficients of its definition.
class UnitDef {
  public:
    std::string name;  //!< Name recorded for the unit component.
    double factor{1.0};  //!< Multiplicative coefficient for the conversion.
    double offset{0.0};  //!< Additive coefficient for the conversion.
    UnitDef() = default;
    /// Construct a unit component with a zero offset.
    UnitDef(std::string_view unitName, double multiplier): name(unitName), factor(multiplier) {}
};

/** data class for storing fmi unit information*/
class FmiUnit: public UnitDef {
  public:
    std::vector<UnitDef> baseUnits;  //!< Exponents of the SI base units in the unit definition.
    std::vector<UnitDef> displayUnits;  //!< Display unit definitions associated with this unit.
    units::precise_unit unitValue;  //!< The unit resolved from the base unit exponents.
    bool hasBaseUnit{false};  //!< True once buildBaseUnit has resolved unitValue.
    /// Resolve the base unit exponents into unitValue.
    /// @throws std::invalid_argument for unknown base units or non-finite scale and offset values.
    void buildBaseUnit();
};

/// Linear or affine conversion from model values to interface values.
struct FmiUnitMapping {
    std::string unit;  //!< The unit the interface value is expressed in.
    double factor{1.0};  //!< Multiplicative coefficient applied to a model value.
    double offset{0.0};  //!< Additive coefficient applied after the multiplication.
    bool relative{false};  //!< True when the quantity is a difference and carries no offset.

    /// Convert a model value to the interface unit.
    [[nodiscard]] double toInterface(double value) const { return (value * factor) + offset; }
    /// Convert an interface value back to the model unit.
    [[nodiscard]] double toModel(double value) const { return (value - offset) / factor; }
    /// Re-express the mapping in another unit with the same base dimensions.
    /// @throws std::invalid_argument if the units are incompatible.
    [[nodiscard]] FmiUnitMapping inUnits(const std::string& target) const;
};

/// Resolve a unit name against the unit definitions of a model description.
/// @param name the unit name referenced by a variable or type
/// @param relative whether the quantity is relative (a difference) rather than absolute
/// @param definitions the unit definitions of the model description
/// @return the mapping from model values to the resolved unit
[[nodiscard]] FmiUnitMapping
    resolveFmiUnit(std::string_view name, bool relative, const std::vector<FmiUnit>& definitions);
