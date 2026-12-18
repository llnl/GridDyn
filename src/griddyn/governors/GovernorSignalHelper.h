/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#include "../Governor.h"
#include "../SignalMath.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace griddyn::governors::detail {
template<std::size_t N>
using GovernorSignal = signal_math::Signal<N, 3>;

template<std::size_t N>
GovernorSignal<N> constant(double value)
{
    return GovernorSignal<N>::constant(value);
}

template<std::size_t N>
GovernorSignal<N> state(double value, index_t index)
{
    return GovernorSignal<N>::stateVariable(value, index);
}

template<std::size_t N>
GovernorSignal<N> input(const IOdata& inputs, index_t index)
{
    return GovernorSignal<N>::inputVariable(inputs[index], index);
}

/** Select the saturated derivative at either governor limit. */
template<std::size_t N>
GovernorSignal<N> clamp(const GovernorSignal<N>& left, double lower, double upper)
{
    if (left.value <= lower) {
        return constant<N>(lower);
    }
    if (left.value >= upper) {
        return constant<N>(upper);
    }
    return left;
}
/// Governor evaluation containing the output and state rates.
template<std::size_t N>
struct GovernorEvaluation {
    /// Governor output with sensitivities.
    GovernorSignal<N> mOutput;
    /// State rates with sensitivities.
    std::array<GovernorSignal<N>, N> mRate{};
};

/** RK4 with held inputs and substeps bounded by the fastest block time. */
template<std::size_t N, class Evaluate>
void advance(double* states, index_t count, double elapsedTime, double maxStep, Evaluate evaluate)
{
    const auto steps = static_cast<std::size_t>(std::max(1.0, std::ceil(elapsedTime / maxStep)));
    const double timeStep = elapsedTime / static_cast<double>(steps);
    std::array<double, N> trial{};
    for (std::size_t step = 0; step < steps; ++step) {
        const auto firstStage = evaluate(states);
        for (index_t index = 0; index < count; ++index) {
            trial[index] = states[index] + timeStep * firstStage.mRate[index].value / 2.0;
        }
        const auto secondStage = evaluate(trial.data());
        for (index_t index = 0; index < count; ++index) {
            trial[index] = states[index] + timeStep * secondStage.mRate[index].value / 2.0;
        }
        const auto thirdStage = evaluate(trial.data());
        for (index_t index = 0; index < count; ++index) {
            trial[index] = states[index] + timeStep * thirdStage.mRate[index].value;
        }
        const auto fourthStage = evaluate(trial.data());
        for (index_t index = 0; index < count; ++index) {
            states[index] += timeStep *
                (firstStage.mRate[index].value + 2.0 * secondStage.mRate[index].value +
                 2.0 * thirdStage.mRate[index].value + fourthStage.mRate[index].value) /
                6.0;
        }
    }
}
template<std::size_t N, class Locations>
void writeJacobian(const GovernorEvaluation<N>& evaluation,
                   const Locations& locations,
                   const StateData& stateData,
                   MatrixData<double>& matrix,
                   const IOlocs& inputLocs,
                   const SolverMode& mode)
{
    const auto write = [&](index_t row, const GovernorSignal<N>& signal) {
        if (!isAlgebraicOnly(mode)) {
            for (index_t index = 0; index < locations.diffSize; ++index) {
                if (signal.state[index] != 0.0) {
                    matrix.assign(row, locations.diffOffset + index, signal.state[index]);
                }
            }
        }
        for (std::size_t index = 0; index < std::min(inputLocs.size(), signal.input.size());
             ++index) {
            if (signal.input[index] != 0.0) {
                matrix.assignCheckCol(row, inputLocs[index], signal.input[index]);
            }
        }
    };
    if (hasAlgebraic(mode)) {
        write(locations.algOffset, evaluation.mOutput);
        matrix.assign(locations.algOffset, locations.algOffset, -1.0);
    }
    if (hasDifferential(mode)) {
        for (index_t index = 0; index < locations.diffSize; ++index) {
            const index_t row = locations.diffOffset + index;
            write(row, evaluation.mRate[index]);
            matrix.assign(row, row, -stateData.cj);
        }
    }
}
}  // namespace griddyn::governors::detail
