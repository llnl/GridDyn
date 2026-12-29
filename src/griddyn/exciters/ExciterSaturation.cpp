/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "ExciterSaturation.h"

#include "core/CoreExceptions.h"
#include <cmath>
#include <string>
#include <string_view>
#include <utility>

namespace griddyn::exciters::detail {
bool saturationDisabled(const SaturationPoints& points, SaturationDisabled rule)
{
    switch (rule) {
        case SaturationDisabled::FIRST_ZERO:
            return points.mSe1 == 0.0;
        case SaturationDisabled::SECOND_ZERO:
            return points.mSe2 == 0.0;
        case SaturationDisabled::BOTH_ZERO:
        default:
            return points.mSe1 == 0.0 && points.mSe2 == 0.0;
    }
}

void configureSaturation(utilities::Saturation& curve,
                         SaturationPoints points,
                         const SaturationRule& rule,
                         std::string_view model)
{
    if (saturationDisabled(points, rule.mDisabled)) {
        curve.setType(utilities::Saturation::SaturationType::NONE);
        return;
    }
    if (rule.mOrder == SaturationOrder::SORTED && points.mE1 > points.mE2) {
        std::swap(points.mE1, points.mE2);
        std::swap(points.mSe1, points.mSe2);
    }
    const bool feedback = rule.mQuantity == SaturationQuantity::FEEDBACK;
    const double first = feedback ? points.mE1 * points.mSe1 : points.mSe1;
    const double second = feedback ? points.mE2 * points.mSe2 : points.mSe2;

    const bool finite = std::isfinite(points.mE1) && std::isfinite(points.mE2) &&
        std::isfinite(first) && std::isfinite(second);
    const bool negative =
        points.mE1 < 0.0 || points.mE2 <= 0.0 || points.mSe1 < 0.0 || points.mSe2 < 0.0;
    const bool zeroVoltage = rule.mPositiveVoltages && points.mE1 == 0.0;
    const bool zeroFactor = rule.mPositiveFactors && (points.mSe1 == 0.0 || points.mSe2 == 0.0);
    const bool increasing =
        rule.mOrder == SaturationOrder::INCREASING || rule.mOrder == SaturationOrder::SORTED;
    const bool misordered = increasing ?
        (points.mE2 <= points.mE1 || second <= first) :
        (rule.mOrder == SaturationOrder::DISTINCT && points.mE1 == points.mE2);
    if (!finite || negative || zeroVoltage || zeroFactor || misordered) {
        throw InvalidParameterValue(std::string{model} + " saturation points");
    }

    curve.setType(rule.mType);
    curve.setParam(points.mE1, first, points.mE2, second);
    if (rule.mFitTolerance > 0.0) {
        const double firstError = std::abs(curve(points.mE1) - first);
        const double secondError = std::abs(curve(points.mE2) - second);
        // Written so that a nonfinite fit also fails.
        if (!(firstError <= rule.mFitTolerance && secondError <= rule.mFitTolerance)) {
            throw InvalidParameterValue(std::string{model} + " saturation fit");
        }
    }
}
}  // namespace griddyn::exciters::detail
