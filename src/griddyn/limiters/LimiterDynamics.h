/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../BlockDynamics.h"
#include "../ExcitationLimiter.h"
#include "../SignalMath.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace griddyn::limiters::detail {
template<std::size_t N>
using Signal = signal_math::Signal<N, excitationLimiterInputCount>;

template<std::size_t N>
Signal<N> constant(double value)
{
    return Signal<N>::constant(value);
}

template<std::size_t N>
Signal<N> state(double value, index_t index)
{
    return Signal<N>::stateVariable(value, index);
}

template<std::size_t N>
Signal<N> input(const IOdata& inputs, index_t index)
{
    return Signal<N>::inputVariable(inputs[index], index);
}

template<std::size_t N>
Signal<N> power(const Signal<N>& signal, int exponent)
{
    if (exponent == 0) {
        return constant<N>(1.0);
    }
    return applyFunction(signal,
                         std::pow(signal.value, exponent),
                         exponent * std::pow(signal.value, exponent - 1));
}

template<std::size_t N>
Signal<N> reciprocal(const Signal<N>& signal)
{
    return applyFunction(signal, 1.0 / signal.value, -1.0 / (signal.value * signal.value));
}

template<std::size_t N>
Signal<N> magnitude(const Signal<N>& firstComponent, const Signal<N>& secondComponent)
{
    const double value = std::hypot(firstComponent.value, secondComponent.value);
    if (value <= 1e-14) {
        return constant<N>(0.0);
    }
    auto result = addSignals(scaleSignal(firstComponent, firstComponent.value / value),
                             scaleSignal(secondComponent, secondComponent.value / value));
    result.value = value;
    return result;
}

template<std::size_t N>
Signal<N> clamp(const Signal<N>& signal, double minimum, double maximum)
{
    // Use the interior derivative at the lower bound and the saturated
    // derivative at the upper bound for these piecewise-smooth equations.
    if (signal.value < minimum || signal.value >= maximum) {
        return constant<N>(std::clamp(signal.value, minimum, maximum));
    }
    return signal;
}

template<std::size_t N>
Signal<N> limitedRate(const Signal<N>& drive, double value, double minimum, double maximum)
{
    return ((value <= minimum && drive.value < 0.0) || (value >= maximum && drive.value > 0.0)) ?
        constant<N>(0.0) :
        drive;
}

/// Result of evaluating the limiter output and differential rates.
template<count_t N>
struct Evaluation {
    /// Limiter output and sensitivities.
    Signal<N> mOutput;
    /// Differential state rates and sensitivities.
    std::array<Signal<N>, N> mRates{};
};

/** Solver equations of a limiter with one algebraic output and N differential states. */
template<count_t N>
class LimiterDynamics:
    public block_dynamics::BlockEquations<ExcitationLimiter, Evaluation<N>, N, 1> {
  public:
    /// Construct a limiter model with the supplied object name.
    explicit LimiterDynamics(const std::string& name):
        block_dynamics::BlockEquations<ExcitationLimiter, Evaluation<N>, N, 1>(name)
    {
    }
};
}  // namespace griddyn::limiters::detail
