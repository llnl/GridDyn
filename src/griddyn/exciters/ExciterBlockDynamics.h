/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../BlockDynamics.h"
#include "ExciterSignalHelper.h"
#include "core/CoreExceptions.h"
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

/// Solver equations and state limits shared with the other block-diagram models.
template<index_t N>
using ExciterBlockEquations = block_dynamics::
    LimitedBlockEquations<Exciter, ExciterBlockEvaluation<N>, N, 1, exciterInputCount>;

/** Root-driven anti-windup and explicit integration for block-diagram exciters. */
template<index_t N>
class ExciterBlockDynamics: public ExciterBlockEquations<N> {
  public:
    /// Create an exciter with one algebraic output, N differential states, and one root per state.
    explicit ExciterBlockDynamics(const std::string& objName): ExciterBlockEquations<N>(objName)
    {
        this->m_inputSize = exciterInputCount;
    }

    void rootTrigger(CoreTime /*time*/,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& mode) override
    {
        const auto root = this->offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        const auto result = this->evaluateBlocks(inputs, this->m_state.data() + 1);
        for (index_t index = 0; index < N; ++index) {
            if (rootMask[root + index] == 0) {
                continue;
            }
            if (this->mLimitDirection[index] != 0) {
                this->m_state[index + 1] = std::clamp(this->m_state[index + 1],
                                                      result.mLower[index].value,
                                                      result.mUpper[index].value);
                this->mLimitDirection[index] = 0;
                this->alert(this, JAC_COUNT_INCREASE);
            } else {
                const double lowerDistance = this->m_state[index + 1] - result.mLower[index].value;
                const double upperDistance = result.mUpper[index].value - this->m_state[index + 1];
                this->mLimitDirection[index] = lowerDistance < upperDistance ? -1 : 1;
                if (!result.mVariableLimit[index]) {
                    this->m_state[index + 1] = this->mLimitDirection[index] < 0 ?
                        result.mLower[index].value :
                        result.mUpper[index].value;
                }
                this->alert(this, JAC_COUNT_DECREASE);
            }
        }
        this->m_state[0] = this->evaluateBlocks(inputs, this->m_state.data() + 1).mOutput.value;
    }

    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel /*level*/) override
    {
        const auto loc = this->offsets.getLocations(data, mode, this);
        const auto result = this->evaluateBlocks(inputs, loc.diffStateLoc);
        bool changed = false;
        for (index_t index = 0; index < N; ++index) {
            const int previous = this->mLimitDirection[index];
            const double rate = result.mRates[index].value;
            if ((previous > 0 &&
                 (rate < -this->rootMargin ||
                  loc.diffStateLoc[index] < result.mUpper[index].value - this->rootMargin)) ||
                (previous < 0 &&
                 (rate > this->rootMargin ||
                  loc.diffStateLoc[index] > result.mLower[index].value + this->rootMargin))) {
                this->m_state[index + 1] = std::clamp(loc.diffStateLoc[index],
                                                      result.mLower[index].value,
                                                      result.mUpper[index].value);
                this->mLimitDirection[index] = 0;
            } else if (previous == 0) {
                if (loc.diffStateLoc[index] >= result.mUpper[index].value &&
                    rate >= -this->rootMargin) {
                    this->mLimitDirection[index] = 1;
                } else if (loc.diffStateLoc[index] <= result.mLower[index].value &&
                           rate <= this->rootMargin) {
                    this->mLimitDirection[index] = -1;
                }
            }
            changed = changed || previous != this->mLimitDirection[index];
        }
        if (changed) {
            this->alert(this, JAC_COUNT_CHANGE);
        }
        return changed ? ChangeCode::JACOBIAN_CHANGE : ChangeCode::NO_CHANGE;
    }

    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*mode*/) override
    {
        const double interval = time - this->prevTime;
        if (interval < 0.0) {
            throw InvalidParameterValue("exciter timestep must advance time");
        }
        const double maximumStep = inputStepLimit(inputs);
        const auto steps = std::max(1, static_cast<int>(std::ceil(interval / maximumStep)));
        const double step = interval / steps;
        for (int substep = 0; substep < steps; ++substep) {
            rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            auto first = this->boundedEvaluation(inputs, this->m_state.data() + 1);
            std::array<double, N> predictor{};
            for (index_t index = 0; index < N; ++index) {
                predictor[index] = this->m_state[index + 1] + (step * first.mRates[index].value);
            }
            projectStates(inputs, predictor.data());
            const auto second = this->boundedEvaluation(inputs, predictor.data());
            for (index_t index = 0; index < N; ++index) {
                this->m_state[index + 1] +=
                    0.5 * step * (first.mRates[index].value + second.mRates[index].value);
            }
            projectStates(inputs, this->m_state.data() + 1);
        }
        initializeLimitDirections(inputs);
        this->m_state[0] = this->evaluateBlocks(inputs, this->m_state.data() + 1).mOutput.value;
        this->prevTime = time;
    }

  protected:
    /// Local signal value with derivatives with respect to inputs and block states.
    using Signal = ExciterSignal<N>;
    /// Result of evaluating the block equations and their anti-windup bounds.
    using Evaluation = ExciterBlockEvaluation<N>;

    /// Return the maximum explicit integration step in seconds for the configured model.
    virtual double explicitStepLimit() const = 0;
    /** Allow source-dependent closed-loop gains to constrain explicit integration. */
    virtual double inputStepLimit(const IOdata& /*inputs*/) const { return explicitStepLimit(); }

    /// Reset limiter directions, set the initial limit policy, and record the starting time.
    void initializeBlockDynamics(CoreTime time, std::uint32_t flags)
    {
        this->setInitialLimitPolicy(flags);
        this->mLimitDirection.fill(0);
        this->prevTime = time;
    }

    /// Validate initialized states and block rates, then publish field voltage and voltage
    /// reference.
    void finishInitialization(const IOdata& inputs, IOdata& fieldSet)
    {
        const auto result = this->evaluateBlocks(inputs, this->m_state.data() + 1);
        this->validateInitialization(result, "exciter");
        initializeLimitDirections(inputs);
        this->m_state[0] = result.mOutput.value;
        std::fill(this->m_dstate_dt.begin(), this->m_dstate_dt.end(), 0.0);
        fieldSet.resize(std::max<std::size_t>(fieldSet.size(), 2));
        fieldSet[exciterVsetInLocation] = this->Vref;
    }

    /// Export input sensitivities and translate state sensitivities to solver locations.
    ExciterFeedbackData
        exportSignal(const Signal& signal, const StateData& data, const SolverMode& mode) const
    {
        const auto loc = this->offsets.getLocations(data, mode, this);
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
        return block_dynamics::explicitStepSize(0.05, constants);
    }

  private:
    void projectStates(const IOdata& inputs, double states[]) const
    {
        const auto result = this->evaluateBlocks(inputs, states);
        for (index_t index = 0; index < N; ++index) {
            if (result.mVariableLimit[index] && this->mLimitDirection[index] != 0) {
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
