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
/** Field loop, rheostat travel, and fast contacts of the IEEE Type 4 family. */
class ExciterRheostat: public detail::ExciterBlockDynamics<3> {
  public:
    const ModelDescription& getModelDescription() const override;
    using Exciter::set;
    void set(std::string_view parameter, double value, units::unit unit = units::defunit) override;
    double get(std::string_view parameter, units::unit unit = units::defunit) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    /// Evaluate block-limit roots and the rheostat contact and deadband boundaries.
    /// @param inputs Exciter inputs at the evaluation point.
    /// @param data Current solver state.
    /// @param[out] roots Array for root values, indexed by solver location.
    /// @param mode Solver mode used to locate states and roots.
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    /// Handle block-limit roots and recompute the contact and deadband regions at a crossing.
    /// @param time Simulation time of the crossing.
    /// @param inputs Exciter inputs at the crossing.
    /// @param mask Triggered roots indexed by solver location.
    /// @param mode Solver mode used to locate the roots.
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
    /// Check block limits and update the active contact and deadband regions.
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
    /// Construct an excitation model with the supplied object name.
    explicit ExciterRheostat(const std::string& name);
    /// Determine whether the variant uses a filtered terminal voltage measurement.
    virtual bool filteredVoltage() const = 0;
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    /// Copy the rheostat exciter parameters to the target model.
    void copyParametersTo(ExciterRheostat& target) const;
    /// Voltage-error rheostat deadband.
    double mKr = 0.02;
    /// Terminal-voltage transducer time (seconds).
    double mTr = 0.02;

  private:
    void resetEffectiveLimits();
    Signal voltageError(const IOdata& inputs, const double states[]) const;
    Signal fieldFeedback(const Signal& field) const;
    static int region(double error, double threshold);
    static void contactRoots(double error, double threshold, int region, double roots[]);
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
    bool mSpeedMultiplier = false;
    int mFastRegion = 0;
    int mDeadbandRegion = 0;
    utilities::Saturation mSaturation{utilities::Saturation::SaturationType::NONE};
};
}  // namespace griddyn::exciters
