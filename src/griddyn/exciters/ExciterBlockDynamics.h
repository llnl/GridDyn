/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterSignalHelper.h"
#include "core/CoreExceptions.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

namespace griddyn::exciters::detail {
/** Use the interior derivative at a lower bound and the saturated upper branch. */
template<std::size_t N>
ExciterSignal<N> boundedSignal(const ExciterSignal<N>& signal,
                               const ExciterSignal<N>& lower,
                               const ExciterSignal<N>& upper)
{
    if (signal.value < lower.value) {
        return lower;
    }
    if (signal.value >= upper.value) {
        return upper;
    }
    return signal;
}

template<std::size_t N>
ExciterSignal<N> boundedSignal(const ExciterSignal<N>& signal, double lower, double upper)
{
    return boundedSignal(signal, constantSignal<N>(lower), constantSignal<N>(upper));
}
/** Equations and optional anti-windup bounds of a block-diagram exciter. */
template<std::size_t N>
struct ExciterBlockEvaluation {
    ExciterSignal<N> mOutput;  //!< Exciter output and its sensitivities before solver assembly.
    std::array<ExciterSignal<N>, N> mRates{};  //!< Unconstrained rates for the differential states.
    /// Lower state bounds, including sensitivities for signal-driven bounds.
    std::array<ExciterSignal<N>, N> mLower{};
    /// Upper state bounds, including sensitivities for signal-driven bounds.
    std::array<ExciterSignal<N>, N> mUpper{};
    /// Whether each state's bounds must be recomputed from the current signals.
    std::array<bool, N> mVariableLimit{};

    ExciterBlockEvaluation()
    {
        for (std::size_t index = 0; index < N; ++index) {
            mLower[index] = constantSignal<N>(-std::numeric_limits<double>::infinity());
            mUpper[index] = constantSignal<N>(std::numeric_limits<double>::infinity());
        }
    }
};

/** Shared solver equations, root-driven anti-windup, and explicit integration. */
template<index_t N>
class ExciterBlockDynamics: public Exciter {
  public:
    /// Create an exciter with one algebraic output, N differential states, and one root per state.
    explicit ExciterBlockDynamics(const std::string& objName): Exciter(objName)
    {
        m_inputSize = exciterInputCount;
        offsets.local().local.algSize = 1;
        offsets.local().local.diffSize = N;
        offsets.local().local.algRoots = N;
        offsets.local().local.jacSize = (N + 1) * (N + 1 + exciterInputCount);
    }

    void residual(const IOdata& inputs,
                  const StateData& data,
                  double residual[],
                  const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, residual, mode, this);
        const auto result = constrainedEvaluation(inputs, loc.diffStateLoc);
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
            const auto result = constrainedEvaluation(inputs, loc.diffStateLoc);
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
            loc.destLoc[0] = evaluateBlocks(inputs, loc.diffStateLoc).mOutput.value;
        }
    }

    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = constrainedEvaluation(inputs, loc.diffStateLoc);
        auto write = [&](index_t row, const ExciterSignal<N>& signal, bool differential) {
            if (!isAlgebraicOnly(mode)) {
                for (index_t column = 0; column < N; ++column) {
                    if (signal.state[column] != 0.0 &&
                        (!differential || row != loc.diffOffset + column)) {
                        matrix.assign(row, loc.diffOffset + column, signal.state[column]);
                    }
                }
            }
            for (index_t input = 0; input < exciterInputCount; ++input) {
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

    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override
    {
        const auto root = offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        for (index_t index = 0; index < N; ++index) {
            if (mLimitDirection[index] != 0) {
                double release = mLimitDirection[index] * result.mRates[index].value;
                if (result.mVariableLimit[index]) {
                    const double distance = mLimitDirection[index] > 0 ?
                        loc.diffStateLoc[index] - result.mUpper[index].value :
                        result.mLower[index].value - loc.diffStateLoc[index];
                    release = std::min(release, distance);
                }
                roots[root + index] = release + rootMargin;
            } else {
                roots[root + index] =
                    std::min(loc.diffStateLoc[index] - result.mLower[index].value,
                             result.mUpper[index].value - loc.diffStateLoc[index]) +
                    rootMargin;
                if (!std::isfinite(roots[root + index])) {
                    roots[root + index] = 1.0;
                }
            }
        }
    }

    void rootTrigger(CoreTime /*time*/,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& mode) override
    {
        const auto root = offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        const auto result = evaluateBlocks(inputs, m_state.data() + 1);
        for (index_t index = 0; index < N; ++index) {
            if (rootMask[root + index] == 0) {
                continue;
            }
            if (mLimitDirection[index] != 0) {
                m_state[index + 1] = std::clamp(m_state[index + 1],
                                                result.mLower[index].value,
                                                result.mUpper[index].value);
                mLimitDirection[index] = 0;
                alert(this, JAC_COUNT_INCREASE);
            } else {
                const double lowerDistance = m_state[index + 1] - result.mLower[index].value;
                const double upperDistance = result.mUpper[index].value - m_state[index + 1];
                mLimitDirection[index] = lowerDistance < upperDistance ? -1 : 1;
                if (!result.mVariableLimit[index]) {
                    m_state[index + 1] = mLimitDirection[index] < 0 ? result.mLower[index].value :
                                                                      result.mUpper[index].value;
                }
                alert(this, JAC_COUNT_DECREASE);
            }
        }
        m_state[0] = evaluateBlocks(inputs, m_state.data() + 1).mOutput.value;
    }

    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel /*level*/) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        bool changed = false;
        for (index_t index = 0; index < N; ++index) {
            const int previous = mLimitDirection[index];
            const double rate = result.mRates[index].value;
            if ((previous > 0 &&
                 (rate < -rootMargin ||
                  loc.diffStateLoc[index] < result.mUpper[index].value - rootMargin)) ||
                (previous < 0 &&
                 (rate > rootMargin ||
                  loc.diffStateLoc[index] > result.mLower[index].value + rootMargin))) {
                m_state[index + 1] = std::clamp(loc.diffStateLoc[index],
                                                result.mLower[index].value,
                                                result.mUpper[index].value);
                mLimitDirection[index] = 0;
            } else if (previous == 0) {
                if (loc.diffStateLoc[index] >= result.mUpper[index].value && rate >= -rootMargin) {
                    mLimitDirection[index] = 1;
                } else if (loc.diffStateLoc[index] <= result.mLower[index].value &&
                           rate <= rootMargin) {
                    mLimitDirection[index] = -1;
                }
            }
            changed = changed || previous != mLimitDirection[index];
        }
        if (changed) {
            alert(this, JAC_COUNT_CHANGE);
        }
        return changed ? ChangeCode::JACOBIAN_CHANGE : ChangeCode::NO_CHANGE;
    }

    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*mode*/) override
    {
        const double interval = time - prevTime;
        if (interval < 0.0) {
            throw InvalidParameterValue("exciter timestep must advance time");
        }
        const double maximumStep = inputStepLimit(inputs);
        const auto steps = std::max(1, static_cast<int>(std::ceil(interval / maximumStep)));
        const double step = interval / steps;
        for (int substep = 0; substep < steps; ++substep) {
            rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            auto first = explicitEvaluation(inputs, m_state.data() + 1);
            std::array<double, N> predictor{};
            for (index_t index = 0; index < N; ++index) {
                predictor[index] = m_state[index + 1] + (step * first.mRates[index].value);
            }
            projectStates(inputs, predictor.data());
            const auto second = explicitEvaluation(inputs, predictor.data());
            for (index_t index = 0; index < N; ++index) {
                m_state[index + 1] +=
                    0.5 * step * (first.mRates[index].value + second.mRates[index].value);
            }
            projectStates(inputs, m_state.data() + 1);
        }
        initializeLimitDirections(inputs);
        m_state[0] = evaluateBlocks(inputs, m_state.data() + 1).mOutput.value;
        prevTime = time;
    }

  protected:
    /// Local signal value with derivatives with respect to inputs and block states.
    using Signal = ExciterSignal<N>;
    /// Result of evaluating the block equations and their anti-windup bounds.
    using Evaluation = ExciterBlockEvaluation<N>;

    /// Evaluate the output, unconstrained state rates, and state bounds for the exciter.
    virtual Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const = 0;
    /// Return the maximum explicit integration step in seconds for the configured model.
    virtual double explicitStepLimit() const = 0;
    /** Allow source-dependent closed-loop gains to constrain explicit integration. */
    virtual double inputStepLimit(const IOdata& /*inputs*/) const { return explicitStepLimit(); }

    /// Reset limiter directions, set the initial limit policy, and record the starting time.
    void initializeBlockDynamics(CoreTime time, std::uint32_t flags)
    {
        setInitialLimitPolicy(flags);
        mLimitDirection.fill(0);
        prevTime = time;
    }

    /// Validate initialized states and block rates, then publish field voltage and voltage
    /// reference.
    void finishInitialization(const IOdata& inputs, IOdata& fieldSet)
    {
        for (const double state : m_state) {
            if (!std::isfinite(state)) {
                throw InvalidParameterValue("exciter initial state is nonfinite");
            }
        }
        const auto result = evaluateBlocks(inputs, m_state.data() + 1);
        if (!std::isfinite(result.mOutput.value)) {
            throw InvalidParameterValue("exciter initial field output is nonfinite");
        }
        for (const auto& rate : result.mRates) {
            if (!std::isfinite(rate.value)) {
                throw InvalidParameterValue("exciter initial block rate is nonfinite");
            }
        }
        initializeLimitDirections(inputs);
        m_state[0] = result.mOutput.value;
        std::fill(m_dstate_dt.begin(), m_dstate_dt.end(), 0.0);
        fieldSet.resize(std::max<std::size_t>(fieldSet.size(), 2));
        fieldSet[exciterVsetInLocation] = Vref;
    }

    /// Export input sensitivities and translate state sensitivities to solver locations.
    ExciterFeedbackData
        exportSignal(const Signal& signal, const StateData& data, const SolverMode& mode) const
    {
        const auto loc = offsets.getLocations(data, mode, this);
        ExciterFeedbackData result;
        result.value = signal.value;
        result.inputDerivatives = signal.input;
        if (!isAlgebraicOnly(mode)) {
            for (index_t index = 0; index < N; ++index) {
                if (signal.state[index] != 0.0) {
                    result.stateDerivatives.push_back(
                        {.location = loc.diffOffset + index, .value = signal.state[index]});
                }
            }
        }
        return result;
    }

    /// Require a full input vector and finite terminal-voltage, reference, and limiter signals.
    static void validateInputs(const IOdata& inputs)
    {
        if (inputs.size() < exciterInputCount) {
            throw InvalidParameterValue("exciter requires the complete controller input vector");
        }
        for (const auto index : {exciterVoltageInLocation,
                                 exciterVsetInLocation,
                                 exciterVssInLocation,
                                 exciterVuelInLocation,
                                 exciterVoelInLocation}) {
            if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
                throw InvalidParameterValue(
                    "exciter voltage or limiter signal is unavailable at input " +
                    std::to_string(index) + ": " + std::to_string(inputs[index]));
            }
        }
    }

    /// Return the smaller of 50 ms and one fifth of the shortest positive time constant.
    static double stepLimit(std::initializer_list<double> constants)
    {
        double limit = 0.05;
        for (const double value : constants) {
            if (value > 0.0) {
                limit = std::min(limit, value * 0.2);
            }
        }
        return limit;
    }

  private:
    static constexpr double rootMargin = 1e-8;
    std::array<int, N> mLimitDirection{};

    Evaluation constrainedEvaluation(const IOdata& inputs, const double states[]) const
    {
        auto result = evaluateBlocks(inputs, states);
        for (index_t index = 0; index < N; ++index) {
            if (mLimitDirection[index] != 0) {
                result.mRates[index] = constantSignal<N>(0.0);
            }
        }
        return result;
    }

    Evaluation explicitEvaluation(const IOdata& inputs, const double states[]) const
    {
        auto result = evaluateBlocks(inputs, states);
        for (index_t index = 0; index < N; ++index) {
            if ((states[index] >= result.mUpper[index].value && result.mRates[index].value > 0.0) ||
                (states[index] <= result.mLower[index].value && result.mRates[index].value < 0.0)) {
                result.mRates[index] = constantSignal<N>(0.0);
            }
        }
        return result;
    }

    void projectStates(const IOdata& inputs, double states[]) const
    {
        const auto result = evaluateBlocks(inputs, states);
        for (index_t index = 0; index < N; ++index) {
            if (result.mVariableLimit[index] && mLimitDirection[index] != 0) {
                continue;
            }
            states[index] =
                std::clamp(states[index], result.mLower[index].value, result.mUpper[index].value);
        }
    }

    void initializeLimitDirections(const IOdata& inputs)
    {
        rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
    }
};
}  // namespace griddyn::exciters::detail
