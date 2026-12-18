/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterBlockDynamics.h"
#include <string>

namespace griddyn::exciters {
/** IEEE Type 2 exciter with regulator-output damping and a two-lag washout. */
class ExciterIEEEX2: public detail::ExciterBlockDynamics<6> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEEX2(const std::string& name = "exciterIEEEX2_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Exciter::set;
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
    /// Determine whether the variant uses field feedback.
    virtual bool fieldFeedbackVariant() const { return false; }

  private:
    struct Diagram {
        Evaluation mEquations;
        Signal mFeedback;
    };
    Diagram diagram(const IOdata& inputs, const double states[]) const;
    Signal saturationFeedback(const Signal& field) const;
    Signal dampingFeedback(const Signal& regulator,
                           const Signal& fieldFeedback,
                           const double states[]) const;
    double mTr = 0.02;
    double mTb = 0.0;
    double mTc = 0.0;
    double make = 1.0;
    double mTe = 1.0;
    double mKf = 0.1;
    double mTf1 = 1.0;
    double mTf2 = 0.2;
    double mE1 = 1.0;
    double mSe1 = 0.0;
    double mE2 = 2.0;
    double mSe2 = 0.0;
    double mSaturationA = 0.0;
    double mSaturationB = 0.0;
};
}  // namespace griddyn::exciters
