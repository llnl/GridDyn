/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "utilities/Saturation.h"
#include <cstdint>
#include <string_view>

namespace griddyn::exciters::detail {
/** Which zero saturation factors turn the characteristic off. Source models differ here. */
enum class SaturationDisabled : std::uint8_t {
    BOTH_ZERO,  //!< Only when SE1 and SE2 are both zero.
    FIRST_ZERO,  //!< When SE1 is zero, regardless of SE2.
    SECOND_ZERO  //!< When SE2 is zero, regardless of SE1.
};

/** Quantity fitted by the stored curve. */
enum class SaturationQuantity : std::uint8_t {
    FEEDBACK,  //!< Field voltage times its factor, E*SE(E).
    FACTOR  //!< The factor SE(E) itself.
};

/** Accepted relationship between the two points of an enabled curve. */
enum class SaturationOrder : std::uint8_t {
    ANY,  //!< No ordering check.
    DISTINCT,  //!< The voltages must differ.
    INCREASING,  //!< Voltage and fitted quantity must both increase.
    SORTED  //!< Swap the points when needed, then require INCREASING.
};

/** Two field voltages and the saturation factor at each. */
struct SaturationPoints {
    double mE1;  //!< First field voltage.
    double mSe1;  //!< Saturation factor at the first voltage.
    double mE2;  //!< Second field voltage.
    double mSe2;  //!< Saturation factor at the second voltage.
};

/** How one exciter model interprets and validates its two saturation points. */
struct SaturationRule {
    SaturationDisabled mDisabled = SaturationDisabled::BOTH_ZERO;  //!< Rule for no saturation.
    SaturationQuantity mQuantity = SaturationQuantity::FEEDBACK;  //!< Quantity to fit.
    /// Curve fitted through the points.
    utilities::Saturation::SaturationType mType =
        utilities::Saturation::SaturationType::CUTOFF_QUADRATIC;
    SaturationOrder mOrder = SaturationOrder::INCREASING;  //!< Required point ordering.
    bool mPositiveVoltages = false;  //!< Reject a zero first voltage.
    bool mPositiveFactors = false;  //!< Reject a zero factor on an enabled curve.
    double mFitTolerance = 0.0;  //!< Largest accepted fit error at the points; zero skips it.
};

/** Test whether the model's rule turns saturation off for these points. */
[[nodiscard]] bool saturationDisabled(const SaturationPoints& points, SaturationDisabled rule);

/** Configure a saturation curve from two points.
 *
 * Disabled saturation selects a zero curve without checking the points. Enabled points must be
 * finite and nonnegative and must satisfy the rule.
 * @param[in,out] curve the curve to configure
 * @param[in] points the two saturation points
 * @param[in] rule the model's interpretation of the points
 * @param[in] model the model name used in error messages
 * @throw InvalidParameterValue if enabled points do not satisfy the rule
 */
void configureSaturation(utilities::Saturation& curve,
                         SaturationPoints points,
                         const SaturationRule& rule,
                         std::string_view model);
}  // namespace griddyn::exciters::detail
