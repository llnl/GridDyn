/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterBlockDynamics.h"
#include <string>
#include <string_view>

namespace griddyn::exciters {
/** IEEE ST3 exciter: compound rectifier source and a single field-voltage regulator. */
class ExciterEXST3 final: public detail::ExciterBlockDynamics<3> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXST3(const std::string& name = "exciterEXST3_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Exciter::set;
    void set(std::string_view parameter, double value, units::unit unit = units::defunit) override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  protected:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;

  private:
    Signal sourceVoltage(const IOdata& inputs) const;
    double mTr = 0.02;
    double mVimax = 0.2;
    double mVimin = -0.2;
    double mKj = 100.0;
    double mTb = 10.0;
    double mTc = 1.0;
    double mKg = 1.0;
    double mKp = 4.0;
    double mKi = 0.1;
    double mEfdmax = 10.0;
    double mKc = 0.1;
    double mXl = 0.0;
    double mVgmax = 10.0;
    double mThetaP = 0.0;
    bool mSpeedMultiplier = false;
};
}  // namespace griddyn::exciters
