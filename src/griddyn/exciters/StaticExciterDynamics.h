/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterBlockDynamics.h"
#include <cstdint>
#include <string>
#include <vector>

namespace griddyn::exciters::detail {
/** Root-selected translation of host limiter actions into static-exciter takeover gates. */
template<index_t N>
class StaticExciterDynamics: public ExciterBlockDynamics<N> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit StaticExciterDynamics(const std::string& name): ExciterBlockDynamics<N>(name)
    {
        this->offsets.local().local.algRoots = N + 2;
    }
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override
    {
        ExciterBlockDynamics<N>::rootTest(inputs, data, roots, mode);
        const auto root = this->offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        roots[root + N] = 1.0;
        roots[root + N + 1] = 1.0;
        if (!mAbsoluteLimiterInputs && usesTakeoverGate(ExciterLimiterSignal::UNDER)) {
            roots[root + N] = mUnderActive ? inputs[exciterVuelInLocation] - releaseThreshold :
                                             pickupThreshold - inputs[exciterVuelInLocation];
        }
        if (!mAbsoluteLimiterInputs && usesTakeoverGate(ExciterLimiterSignal::OVER)) {
            roots[root + N + 1] = mOverActive ? inputs[exciterVoelInLocation] - releaseThreshold :
                                                pickupThreshold - inputs[exciterVoelInLocation];
        }
    }
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override
    {
        const auto root = this->offsets.getRootOffset(mode);
        if (root != kNullLocation && (mask[root + N] != 0 || mask[root + N + 1] != 0)) {
            if (mask[root + N] != 0) {
                mUnderActive = !mUnderActive;
            }
            if (mask[root + N + 1] != 0) {
                mOverActive = !mOverActive;
            }
            this->alert(this, JAC_COUNT_CHANGE);
        }
        ExciterBlockDynamics<N>::rootTrigger(time, inputs, mask, mode);
    }
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel level) override
    {
        const bool previousUnder = mUnderActive;
        const bool previousOver = mOverActive;
        selectLimiterBranches(inputs);
        auto changed = ExciterBlockDynamics<N>::rootCheck(inputs, data, mode, level);
        if (previousUnder != mUnderActive || previousOver != mOverActive) {
            this->alert(this, JAC_COUNT_CHANGE);
            changed = ChangeCode::JACOBIAN_CHANGE;
        }
        return changed;
    }

  protected:
    /// Excitation signal and its linearized sensitivities.
    using Signal = ExciterSignal<N>;
    /// Determine whether the specified limiter uses a takeover gate.
    [[nodiscard]] virtual bool usesTakeoverGate(ExciterLimiterSignal signal) const = 0;
    /// Whether limiter inputs are interpreted as absolute signals.
    bool mAbsoluteLimiterInputs = false;
    /// Initialize the shared static exciter dynamics.
    void initializeStaticDynamics(CoreTime time, std::uint32_t flags)
    {
        this->initializeBlockDynamics(time, flags);
        mUnderActive = mOverActive = false;
    }
    /// Apply the underexcitation limiter gate to the input.
    Signal underGate(const Signal& input, const IOdata& inputs) const
    {
        const auto action = inputSignal<N>(inputs, exciterVuelInLocation);
        if (mAbsoluteLimiterInputs) {
            return action.value > input.value ? action : input;
        }
        return mUnderActive ? addSignals(input, action) : input;
    }
    /// Apply the overexcitation limiter gate to the input.
    Signal overGate(const Signal& input, const IOdata& inputs) const
    {
        const auto action = inputSignal<N>(inputs, exciterVoelInLocation);
        if (mAbsoluteLimiterInputs) {
            return action.value < input.value ? action : input;
        }
        return mOverActive ? subtractSignals(input, action) : input;
    }
    /// Evaluate the terminal voltage magnitude and its sensitivities.
    static Signal terminalMagnitude(const IOdata& inputs)
    {
        const auto direct = inputSignal<N>(inputs, exciterVdInLocation);
        const auto quadrature = inputSignal<N>(inputs, exciterVqInLocation);
        return sqrtSignal(
            addSignals(multiplySignals(direct, direct), multiplySignals(quadrature, quadrature)));
    }

  private:
    static constexpr double pickupThreshold = 2e-7;
    static constexpr double releaseThreshold = 1e-7;
    bool mUnderActive = false;
    bool mOverActive = false;
    void selectLimiterBranches(const IOdata& inputs)
    {
        mUnderActive = !mAbsoluteLimiterInputs && usesTakeoverGate(ExciterLimiterSignal::UNDER) &&
            inputs[exciterVuelInLocation] > (mUnderActive ? releaseThreshold : pickupThreshold);
        mOverActive = !mAbsoluteLimiterInputs && usesTakeoverGate(ExciterLimiterSignal::OVER) &&
            inputs[exciterVoelInLocation] > (mOverActive ? releaseThreshold : pickupThreshold);
    }
};
}  // namespace griddyn::exciters::detail
