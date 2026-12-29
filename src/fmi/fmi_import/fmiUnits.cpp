/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fmiUnits.h"

#include "units/unit_definitions.hpp"
#include "units/units.hpp"
#include "units/units_decl.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

void FmiUnit::buildBaseUnit()
{
    using Base = std::pair<std::string_view, units::precise_unit>;
    static constexpr std::array<Base, 8> bases{{
        {"kg", units::precise::kg},
        {"m", units::precise::m},
        {"s", units::precise::s},
        {"A", units::precise::A},
        {"K", units::precise::K},
        {"mol", units::precise::mol},
        {"cd", units::precise::cd},
        {"rad", units::precise::rad},
    }};
    unitValue = units::precise::one;
    for (const auto& entry : baseUnits) {
        const Base* base = nullptr;
        for (const auto& candidate : bases) {
            if (candidate.first == entry.name) {
                base = &candidate;
                break;
            }
        }
        if (base == nullptr || !std::isfinite(entry.factor) ||
            std::trunc(entry.factor) != entry.factor ||
            entry.factor < std::numeric_limits<int>::min() ||
            entry.factor > std::numeric_limits<int>::max()) {
            throw std::invalid_argument("Invalid base unit exponent in FMI unit " + name);
        }
        unitValue = unitValue * base->second.pow(static_cast<int>(entry.factor));
    }
    if (!std::isfinite(factor) || factor == 0.0 || !std::isfinite(offset)) {
        throw std::invalid_argument("Invalid scale or offset in FMI unit " + name);
    }
}

FmiUnitMapping
    resolveFmiUnit(std::string_view name, bool relative, const std::vector<FmiUnit>& definitions)
{
    if (name.empty()) {
        return {};
    }
    const auto found = std::ranges::find(definitions, name, &FmiUnit::name);
    if (found == definitions.end() || !found->hasBaseUnit) {
        FmiUnitMapping mapping{.unit = std::string(name), .relative = relative};
        if (relative) {
            const auto named = units::unit_from_string(mapping.unit);
            if (named.has_e_flag() && named.has_same_base(units::precise::K)) {
                return mapping.inUnits("K");
            }
        }
        return mapping;
    }
    return {.unit =
                found->unitValue == units::precise::one ? "1" : units::to_string(found->unitValue),
            .factor = found->factor,
            .offset = relative ? 0.0 : found->offset,
            .relative = relative};
}

FmiUnitMapping FmiUnitMapping::inUnits(const std::string& target) const
{
    if (target.empty() || target == unit || unit.empty()) {
        return *this;
    }
    const auto sourceUnit = units::unit_from_string(unit);
    const auto targetUnit = units::unit_from_string(target);
    if (!units::is_valid(sourceUnit) || !units::is_valid(targetUnit) ||
        !sourceUnit.has_same_base(targetUnit) || sourceUnit.is_equation() ||
        targetUnit.is_equation()) {
        throw std::invalid_argument("Incompatible FMU units " + unit + " and " + target);
    }
    const double zero = units::convert(0.0, sourceUnit, targetUnit);
    const double scale = units::convert(1.0, sourceUnit, targetUnit) - zero;
    FmiUnitMapping mapping{.unit = target,
                           .factor = factor * scale,
                           .offset = (offset * scale) + (relative ? 0.0 : zero),
                           .relative = relative};
    if (!std::isfinite(mapping.factor) || mapping.factor == 0.0 || !std::isfinite(mapping.offset)) {
        throw std::invalid_argument("Invalid FMU conversion from " + unit + " to " + target);
    }
    return mapping;
}
