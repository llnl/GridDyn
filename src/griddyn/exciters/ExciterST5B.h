/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterBlockDynamics.h"
#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::exciters {
/** IEEE ST5B with independent voltage, UEL and OEL regulator filter paths. */
class ExciterST5B: public detail::ExciterBlockDynamics<8> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterST5B(const std::string& name = "exciterST5B_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Exciter::set;
    void set(std::string_view parameter, double value, units::unit unit = units::defunit) override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    /// Evaluate block-limit roots and the underexcitation and overexcitation thresholds.
    /// @param inputs Exciter inputs at the evaluation point.
    /// @param data Current solver state.
    /// @param[out] roots Array for root values, indexed by solver location.
    /// @param mode Solver mode used to locate states and roots.
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    /// Update overexcitation and underexcitation limiter selection at a crossing.
    /// @param time Simulation time of the crossing.
    /// @param inputs Exciter inputs at the crossing.
    /// @param mask Triggered roots indexed by solver location.
    /// @param mode Solver mode used to locate the roots.
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
    /// Check block limits and update the active external limiter selection.
    /// @param inputs Exciter inputs at the evaluation point.
    /// @param data Current solver state.
    /// @param mode Solver mode used to locate states and roots.
    /// @param level Depth of the requested root check.
    /// @return The solver change required by the updated model.
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel level) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  protected:
    /// URST5T uses one regulator path and places rectifier drop after the firing lag.
    bool mUrst5t = false;
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;

  private:
    struct InputSignals {
        Signal mMeasured;
        Signal mError;
        Signal mLower;
        Signal mUpper;
        Signal mDrive;
    };
    InputSignals inputSignals(const IOdata& inputs, const double states[]) const;
    static Signal terminalVoltage(const IOdata& inputs);
    Signal limitedLeadLag(const Signal& input,
                          const double states[],
                          index_t slot,
                          double lead,
                          double lag,
                          Evaluation& equations) const;
    double mTr = 0.025;
    double mTc1 = 0.1;
    double mTb1 = 0.2;
    double mTc2 = 1.0;
    double mTb2 = 1.0;
    double mKr = 1.0;
    double mT1 = 0.58;
    double mKc = 0.3;
    double mTuc1 = 1.0;
    double mTub1 = 1.0;
    double mTuc2 = 1.0;
    double mTub2 = 1.0;
    double mToc1 = 1.0;
    double mTob1 = 1.0;
    double mToc2 = 1.0;
    double mTob2 = 1.0;
    bool mAbsoluteLimiterInputs = false;
    bool mUnderActive = false;
    bool mOverActive = false;
};
}  // namespace griddyn::exciters
