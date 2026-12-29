/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "GridComponentHelperClasses.h"
#include "SignalMath.h"
#include "core/CoreExceptions.h"
#include "solvers/SolverMode.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <string>
#include <string_view>

/** Solver plumbing shared by the block-diagram exciters, governors and excitation limiters.
 *
 * A model supplies an evaluation: its outputs in mOutput, one signal or an array of signals, and
 * its state rates in mRates. Models with bounded states also supply mLower and mUpper.
 */
namespace griddyn::block_dynamics {
// Name these templates directly, on one line, when deriving from them. Doxygen does not inherit
// documentation through an alias template or a base name wrapped after its scope operator.
/// Access an output of an evaluation that stores one signal or an array of signals.
template<class Evaluation>
const auto& outputSignal(const Evaluation& evaluation, [[maybe_unused]] index_t index)
{
    if constexpr (requires { evaluation.mOutput[index]; }) {
        return evaluation.mOutput[index];
    } else {
        return evaluation.mOutput;
    }
}

/// Numeric value of a constant bound.
inline double boundValue(double bound)
{
    return bound;
}

/// Numeric value of a signal-driven bound.
template<std::size_t States, std::size_t Inputs, std::size_t Algebraic>
double boundValue(const signal_math::Signal<States, Inputs, Algebraic>& bound)
{
    return bound.value;
}

/// Return the smaller of a maximum step and one fifth of the shortest positive time constant.
inline double explicitStepSize(double maximum, std::initializer_list<double> timeConstants)
{
    for (const double value : timeConstants) {
        if (value > 0.0) {
            maximum = std::min(maximum, value * 0.2);
        }
    }
    return maximum;
}

/** Assemble the analytic Jacobian of outputs and state rates.
 * @param[in] evaluation the outputs and rates with their gradients
 * @param[in] outputCount number of algebraic outputs
 * @param[in] stateCount number of active differential states
 * @param[in] loc solver locations of the model
 * @param[in] stateDerivativeScale the solver's coefficient of the state derivative
 * @param[out] matrix the Jacobian storage
 * @param[in] inputLocs solver locations of the model inputs
 * @param[in] mode the active solver mode
 */
template<class Evaluation, class Locations>
void writeJacobian(const Evaluation& evaluation,
                   index_t outputCount,
                   index_t stateCount,
                   const Locations& loc,
                   double stateDerivativeScale,
                   MatrixData<double>& matrix,
                   const IOlocs& inputLocs,
                   const SolverMode& mode)
{
    const auto write = [&](index_t row, const auto& signal, index_t skippedColumn) {
        if (!isAlgebraicOnly(mode)) {
            for (index_t column = 0; column < stateCount; ++column) {
                if (signal.state[column] != 0.0 && column != skippedColumn) {
                    matrix.assign(row, loc.diffOffset + column, signal.state[column]);
                }
            }
        }
        const auto inputCount = std::min<std::size_t>(signal.input.size(), inputLocs.size());
        for (std::size_t input = 0; input < inputCount; ++input) {
            if (signal.input[input] != 0.0) {
                matrix.assignCheckCol(row, inputLocs[input], signal.input[input]);
            }
        }
    };
    if (hasAlgebraic(mode)) {
        for (index_t index = 0; index < outputCount; ++index) {
            const index_t row = loc.algOffset + index;
            matrix.assign(row, row, -1.0);
            write(row, outputSignal(evaluation, index), kNullLocation);
        }
    }
    if (hasDifferential(mode)) {
        for (index_t index = 0; index < stateCount; ++index) {
            const index_t row = loc.diffOffset + index;
            const auto& rate = evaluation.mRates[index];
            write(row, rate, index);
            matrix.assign(row, row, rate.state[index] - stateDerivativeScale);
        }
    }
}

/** DAE residual, partitioned updates and analytic Jacobian of a block diagram.
 * @tparam Base component class being extended
 * @tparam EvaluationType outputs and state rates of the diagram
 * @tparam StateCount number of differential states
 * @tparam OutputCount number of algebraic outputs, stored ahead of the differential states
 */
template<class Base, class EvaluationType, index_t StateCount, index_t OutputCount>
class BlockEquations: public Base {
  public:
    /// Construct the component and size its solver storage.
    explicit BlockEquations(const std::string& objName): Base(objName)
    {
        using Signal = typename decltype(EvaluationType::mRates)::value_type;
        constexpr index_t inputCount = std::tuple_size_v<decltype(Signal::input)>;
        auto& local = this->offsets.local().local;
        local.algSize = OutputCount;
        local.diffSize = StateCount;
        local.jacSize = (StateCount + OutputCount) * (StateCount + OutputCount + inputCount);
    }

    /// Compute output and state-rate residuals, with held states given a zero rate.
    void residual(const IOdata& inputs,
                  const StateData& data,
                  double residual[],
                  const SolverMode& mode) override
    {
        const auto loc = this->offsets.getLocations(data, residual, mode, this);
        const auto result = solverEvaluation(inputs, loc.diffStateLoc);
        if (hasAlgebraic(mode)) {
            for (index_t index = 0; index < OutputCount; ++index) {
                loc.destLoc[index] = outputSignal(result, index).value - loc.algStateLoc[index];
            }
        }
        if (hasDifferential(mode)) {
            for (index_t index = 0; index < StateCount; ++index) {
                loc.destDiffLoc[index] = result.mRates[index].value - loc.dstateLoc[index];
            }
        }
    }

    /// Compute the state rates for partitioned solutions.
    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double derivative[],
                    const SolverMode& mode) override
    {
        if (hasDifferential(mode)) {
            const auto loc = this->offsets.getLocations(data, derivative, mode, this);
            const auto result = solverEvaluation(inputs, loc.diffStateLoc);
            for (index_t index = 0; index < StateCount; ++index) {
                loc.destDiffLoc[index] = result.mRates[index].value;
            }
        }
    }

    /// Evaluate the algebraic outputs from the current states.
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double update[],
                         const SolverMode& mode,
                         double /*alpha*/) override
    {
        if (hasAlgebraic(mode)) {
            const auto loc = this->offsets.getLocations(data, update, mode, this);
            const auto result = solverEvaluation(inputs, loc.diffStateLoc);
            for (index_t index = 0; index < OutputCount; ++index) {
                loc.destLoc[index] = outputSignal(result, index).value;
            }
        }
    }

    /// Assemble the analytic Jacobian of the residual equations.
    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override
    {
        const auto loc = this->offsets.getLocations(data, mode, this);
        writeJacobian(solverEvaluation(inputs, loc.diffStateLoc),
                      OutputCount,
                      StateCount,
                      loc,
                      data.cj,
                      matrix,
                      inputLocs,
                      mode);
    }

  protected:
    /// Evaluate the equations presented to the solver, with any active state limits applied.
    virtual EvaluationType solverEvaluation(const IOdata& inputs, const double states[]) const = 0;
};

/** Block equations whose states can be held at bounds, with one root function per state.
 *
 * A held state has a zero rate until its rate or a moving bound releases it. Models choose their
 * own limit transitions and explicit integration method.
 */
template<class Base, class EvaluationType, index_t StateCount, index_t OutputCount>
class LimitedBlockEquations: public BlockEquations<Base, EvaluationType, StateCount, OutputCount> {
  public:
    /// Construct the component and reserve one root per state.
    explicit LimitedBlockEquations(const std::string& objName):
        BlockEquations<Base, EvaluationType, StateCount, OutputCount>(objName)
    {
        this->offsets.local().local.algRoots = StateCount;
    }

    /// Compute the distance of each state from its next limit transition.
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override
    {
        const auto root = this->offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        const auto loc = this->offsets.getLocations(data, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        for (index_t index = 0; index < StateCount; ++index) {
            const double lowerDistance = loc.diffStateLoc[index] - boundValue(result.mLower[index]);
            const double upperDistance = boundValue(result.mUpper[index]) - loc.diffStateLoc[index];
            double distance = std::min(lowerDistance, upperDistance);
            if (mLimitDirection[index] != 0) {
                distance = mLimitDirection[index] * result.mRates[index].value;
                if (hasVariableLimit(result, index)) {
                    // A moving bound also releases the state when it moves away from it.
                    distance =
                        std::min(distance,
                                 mLimitDirection[index] > 0 ? -upperDistance : -lowerDistance);
                }
            }
            roots[root + index] = std::isfinite(distance) ? distance + rootMargin : 1.0;
        }
    }

  protected:
    static constexpr double rootMargin = 1e-8;  //!< Offset separating a root from its limit.
    /// Side on which each state is held: 1 for its upper bound, -1 for its lower, 0 when free.
    std::array<int, StateCount> mLimitDirection{};

    /// Evaluate the outputs, unconstrained state rates and state bounds.
    virtual EvaluationType evaluateBlocks(const IOdata& inputs, const double states[]) const = 0;

    EvaluationType solverEvaluation(const IOdata& inputs, const double states[]) const override
    {
        auto result = evaluateBlocks(inputs, states);
        for (index_t index = 0; index < StateCount; ++index) {
            if (mLimitDirection[index] != 0) {
                result.mRates[index] = {};
            }
        }
        return result;
    }

    /// Evaluate the diagram with zero rates for states moving out through a bound.
    EvaluationType boundedEvaluation(const IOdata& inputs, const double states[]) const
    {
        auto result = evaluateBlocks(inputs, states);
        for (index_t index = 0; index < StateCount; ++index) {
            const double rate = result.mRates[index].value;
            if ((states[index] >= boundValue(result.mUpper[index]) && rate > 0.0) ||
                (states[index] <= boundValue(result.mLower[index]) && rate < 0.0)) {
                result.mRates[index] = {};
            }
        }
        return result;
    }

    /// Whether a state's bounds move with the current signals.
    static bool hasVariableLimit([[maybe_unused]] const EvaluationType& evaluation,
                                 [[maybe_unused]] index_t index)
    {
        if constexpr (requires { evaluation.mVariableLimit[index]; }) {
            return evaluation.mVariableLimit[index];
        } else {
            return false;
        }
    }

    /// Reject nonfinite initial states, outputs and rates.
    void validateInitialization(const EvaluationType& result, std::string_view component) const
    {
        const auto require = [component](double value, std::string_view quantity) {
            if (!std::isfinite(value)) {
                throw InvalidParameterValue(std::string{component} + " initial " +
                                            std::string{quantity} + " is nonfinite");
            }
        };
        for (const double state : this->m_state) {
            require(state, "state");
        }
        for (index_t index = 0; index < OutputCount; ++index) {
            require(outputSignal(result, index).value, "output");
        }
        for (const auto& rate : result.mRates) {
            require(rate.value, "block rate");
        }
    }
};
}  // namespace griddyn::block_dynamics
