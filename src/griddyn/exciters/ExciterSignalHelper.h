/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../Exciter.h"
#include "../SignalMath.h"
#include "StaticExciterRectifier.h"
#include <cmath>
#include <cstddef>

namespace griddyn::exciters::detail {
using signal_math::addSignals;
using signal_math::applyFunction;
using signal_math::multiplySignals;
using signal_math::scaleSignal;
using signal_math::subtractSignals;

template<std::size_t StateCount, std::size_t Algebraic = 1>
using ExciterSignal = signal_math::Signal<StateCount, exciterInputCount, Algebraic>;

template<std::size_t StateCount>
ExciterSignal<StateCount> constantSignal(double value)
{
    return ExciterSignal<StateCount>::constant(value);
}

template<std::size_t StateCount>
ExciterSignal<StateCount> algebraicSignal(double value)
{
    auto result = constantSignal<StateCount>(value);
    result.algebraic[0] = 1.0;
    return result;
}

template<std::size_t StateCount>
ExciterSignal<StateCount> stateSignal(double value, index_t index)
{
    return ExciterSignal<StateCount>::stateVariable(value, index);
}

template<std::size_t StateCount>
ExciterSignal<StateCount> inputSignal(const IOdata& inputs, index_t index)
{
    return ExciterSignal<StateCount>::inputVariable(inputs[index], index);
}

template<std::size_t StateCount, std::size_t Algebraic>
ExciterSignal<StateCount, Algebraic>
    divideSignals(const ExciterSignal<StateCount, Algebraic>& numerator,
                  const ExciterSignal<StateCount, Algebraic>& denominator)
{
    if (std::abs(denominator.value) <= 1e-12) {
        return ExciterSignal<StateCount, Algebraic>::constant(0.0);
    }
    const double denominatorSquared = denominator.value * denominator.value;
    return signal_math::transformGradients(
        numerator.value / denominator.value,
        [&](double a, double b) {
            return ((a * denominator.value) - (numerator.value * b)) / denominatorSquared;
        },
        numerator,
        denominator);
}

template<std::size_t StateCount>
ExciterSignal<StateCount> sqrtSignal(const ExciterSignal<StateCount>& signal)
{
    if (signal.value <= 0.0) {
        return constantSignal<StateCount>(0.0);
    }
    const double root = std::sqrt(signal.value);
    return applyFunction(signal, root, 0.5 / root);
}

/** Use the bound's derivative at equality, including when the bound moves. */
template<std::size_t StateCount, std::size_t Algebraic>
ExciterSignal<StateCount, Algebraic>
    clampSignal(const ExciterSignal<StateCount, Algebraic>& signal, double lower, double upper)
{
    if (signal.value <= lower) {
        return ExciterSignal<StateCount, Algebraic>::constant(lower);
    }
    if (signal.value >= upper) {
        return ExciterSignal<StateCount, Algebraic>::constant(upper);
    }
    return signal;
}

template<std::size_t StateCount, std::size_t Algebraic>
ExciterSignal<StateCount, Algebraic> clampSignal(const ExciterSignal<StateCount, Algebraic>& signal,
                                                 const ExciterSignal<StateCount, Algebraic>& lower,
                                                 const ExciterSignal<StateCount, Algebraic>& upper)
{
    if (signal.value <= lower.value) {
        return lower;
    }
    if (signal.value >= upper.value) {
        return upper;
    }
    return signal;
}

template<std::size_t StateCount>
ExciterSignal<StateCount> rectifierFactorSignal(const ExciterSignal<StateCount>& normalizedCurrent)
{
    const auto data = computeRectifierFactor(normalizedCurrent.value);
    return applyFunction(normalizedCurrent, data.factor, data.derivative);
}

template<std::size_t StateCount>
bool integrationBlocked(double state,
                        double minimum,
                        double maximum,
                        const ExciterSignal<StateCount>& drive)
{
    return ((state >= maximum) && (drive.value > 0.0)) ||
        ((state <= minimum) && (drive.value < 0.0));
}
}  // namespace griddyn::exciters::detail
