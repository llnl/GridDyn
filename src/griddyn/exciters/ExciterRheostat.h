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
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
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
    explicit ExciterRheostat(const std::string& name);
    virtual bool filteredVoltage() const = 0;
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    void copyParametersTo(ExciterRheostat& target) const;
    double mKr = 0.02;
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
