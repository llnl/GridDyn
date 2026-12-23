/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../ExcitationLimiter.h"
#include "../GridComponentHelperClasses.h"
#include "../SignalMath.h"
#include "solvers/SolverMode.hpp"
#include "utilities/MatrixData.hpp"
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

/** Shared DAE, partitioned, and analytic-Jacobian implementation. */
template<count_t N>
class LimiterDynamics: public ExcitationLimiter {
  public:
    /// Construct a limiter model with the supplied object name.
    explicit LimiterDynamics(const std::string& name): ExcitationLimiter(name)
    {
        offsets.local().local.algSize = 1;
        offsets.local().local.diffSize = N;
        offsets.local().local.jacSize = (N + 1) * (N + 1 + excitationLimiterInputCount);
    }

    void residual(const IOdata& inputs,
                  const StateData& data,
                  double residual[],
                  const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, residual, mode, this);
        const auto result = evaluate(inputs, loc.diffStateLoc);
        if (hasAlgebraic(mode)) {
            loc.destLoc[0] = result.mOutput.value - loc.algStateLoc[0];
        }
        if (hasDifferential(mode)) {
            for (index_t index = 0; index < N; ++index) {
                loc.destDiffLoc[index] = result.mRates[index].value - loc.dstateLoc[index];
            }
        }
    }

    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double derivative[],
                    const SolverMode& mode) override
    {
        if (hasDifferential(mode)) {
            const auto loc = offsets.getLocations(data, derivative, mode, this);
            const auto result = evaluate(inputs, loc.diffStateLoc);
            for (index_t index = 0; index < N; ++index) {
                loc.destDiffLoc[index] = result.mRates[index].value;
            }
        }
    }

    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double update[],
                         const SolverMode& mode,
                         double /*alpha*/) override
    {
        if (hasAlgebraic(mode)) {
            const auto loc = offsets.getLocations(data, update, mode, this);
            loc.destLoc[0] = evaluate(inputs, loc.diffStateLoc).mOutput.value;
        }
    }

    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = evaluate(inputs, loc.diffStateLoc);
        auto write = [&](index_t row, const Signal<N>& signal, bool differential) {
            if (!isAlgebraicOnly(mode)) {
                for (index_t column = 0; column < N; ++column) {
                    if (signal.state[column] != 0.0 &&
                        (!differential || row != loc.diffOffset + column)) {
                        matrix.assign(row, loc.diffOffset + column, signal.state[column]);
                    }
                }
            }
            for (index_t input = 0; input < excitationLimiterInputCount; ++input) {
                if (signal.input[input] != 0.0) {
                    matrix.assignCheckCol(row, inputLocs[input], signal.input[input]);
                }
            }
        };
        if (hasAlgebraic(mode)) {
            matrix.assign(loc.algOffset, loc.algOffset, -1.0);
            write(loc.algOffset, result.mOutput, false);
        }
        if (hasDifferential(mode)) {
            for (index_t row = 0; row < N; ++row) {
                write(loc.diffOffset + row, result.mRates[row], true);
                matrix.assign(loc.diffOffset + row,
                              loc.diffOffset + row,
                              result.mRates[row].state[row] - data.cj);
            }
        }
    }

  private:
    virtual ::griddyn::limiters::detail::Evaluation<N> evaluate(const IOdata& inputs,
                                                                const double states[]) const = 0;
};
}  // namespace griddyn::limiters::detail
