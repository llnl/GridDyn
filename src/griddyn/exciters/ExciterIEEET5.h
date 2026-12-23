/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterBlockDynamics.h"
#include "utilities/Saturation.h"
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::exciters {
/** Type 5 continuous rheostat with fast raise/lower contacts and a saturated field loop. */
class ExciterIEEET5: public detail::ExciterBlockDynamics<2> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEET5(const std::string& name = "exciterIEEET5_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    double get(std::string_view parameter, units::unit unit = units::defunit) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    /// Evaluate block-limit roots and the fast contact boundaries.
    /// @param inputs Exciter inputs at the evaluation point.
    /// @param data Current solver state.
    /// @param[out] roots Array for root values, indexed by solver location.
    /// @param mode Solver mode used to locate states and roots.
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    /// Handle block-limit roots and recompute the high-speed contact region at a crossing.
    /// @param time Simulation time of the crossing.
    /// @param inputs Exciter inputs at the crossing.
    /// @param mask Triggered roots indexed by solver location.
    /// @param mode Solver mode used to locate the roots.
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
    /// Check block limits and update the active fast contact region.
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
    /// Determine whether the regulator is realized as a lag.
    virtual bool lagRegulator() const { return false; }
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    /// Copy shared type 5 excitation parameters to another model.
    void copyParametersTo(ExciterIEEET5& target) const;
    /// Field-output ceiling.
    double mEfdmax = 6.0;
    /// Field-output floor.
    double mEfdmin = 0.0;

  private:
    Signal voltageError(const IOdata& inputs) const;
    double contactError(const IOdata& inputs) const;
    Signal fieldFeedback(const Signal& field) const;
    void resetEffectiveLimits();
    int contactRegion(double error) const;
    double mTrh = 20.0;
    double mKv = 0.05;
    double mTe = 1.0;
    double make = 1.0;
    double mE1 = 2.0;
    double mSe1 = 0.0;
    double mE2 = 3.0;
    double mSe2 = 0.0;
    double mEffectiveKe = 1.0;
    double mEffectiveMaximum = 6.0;
    double mEffectiveMinimum = -5.1;
    double mContactVoltage = 1.0;
    int mFastRegion = 0;
    utilities::Saturation mSaturation{utilities::Saturation::SaturationType::NONE};
};
}  // namespace griddyn::exciters
