/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "core/CoreExceptions.h"
#include "units/units.hpp"
#include <cmath>
#include <string_view>

namespace griddyn::stabilizers::detail {
/** Convert a per-unit limit, rejecting nonfinite and incompatible values. */
inline double limitValue(std::string_view param, double value, units::unit unitType)
{
    const double proposed = units::convert(value, unitType, units::one);
    if (!std::isfinite(proposed)) {
        throw InvalidParameterValue(param);
    }
    return proposed;
}

/** Assign an upper limit that may not cross its lower limit. */
inline void setUpperLimit(std::string_view param, double proposed, double lower, double& upper)
{
    if (proposed < lower) {
        throw InvalidParameterValue(param);
    }
    upper = proposed;
}

/** Assign a lower limit that may not cross its upper limit. */
inline void setLowerLimit(std::string_view param, double proposed, double& lower, double upper)
{
    if (proposed > upper) {
        throw InvalidParameterValue(param);
    }
    lower = proposed;
}

/** Set one side of an output limiter known by a model-specific name or by vmax/vmin.
 * @return true if the parameter named one of the limits
 */
inline bool setOutputLimit(std::string_view param,
                           double value,
                           units::unit unitType,
                           std::string_view lowerName,
                           double& lower,
                           std::string_view upperName,
                           double& upper)
{
    if (param == upperName || param == "vmax") {
        setUpperLimit(param, limitValue(param, value, unitType), lower, upper);
        return true;
    }
    if (param == lowerName || param == "vmin") {
        setLowerLimit(param, limitValue(param, value, unitType), lower, upper);
        return true;
    }
    return false;
}

/** Set one side of the terminal-voltage window outside which the stabilizer output is cut off.
 * Zero disables that side, following the PSS/E convention.
 * @return true if the parameter named one of the cutoffs
 */
inline bool setVoltageCutoff(std::string_view param,
                             double value,
                             units::unit unitType,
                             double& lower,
                             double& upper)
{
    constexpr double disabledCutoff = 999.0;
    if (param == "vcu") {
        const double proposed = limitValue(param, value, unitType);
        setUpperLimit(param, proposed == 0.0 ? disabledCutoff : proposed, lower, upper);
        return true;
    }
    if (param == "vcl") {
        const double proposed = limitValue(param, value, unitType);
        setLowerLimit(param, proposed == 0.0 ? -disabledCutoff : proposed, lower, upper);
        return true;
    }
    return false;
}
}  // namespace griddyn::stabilizers::detail
