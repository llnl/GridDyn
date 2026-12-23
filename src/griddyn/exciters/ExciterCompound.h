/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterBlockDynamics.h"
#include <cstdint>
#include <string>

namespace griddyn::exciters {
/** Shared blocks with distinct IEEEX3, EXST2 additive, and EXST2A multiplicative sources. */
class ExciterCompound: public detail::ExciterBlockDynamics<5> {
  public:
    const ModelDescription& getModelDescription() const override;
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
    /// Select the compound-source coupling configuration.
    enum class Coupling : std::uint8_t { IEEE_X3, ST2, ST2A };
    /// Construct a named compound exciter with the specified coupling.
    ExciterCompound(const std::string& name, Coupling coupling);
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    double inputStepLimit(const IOdata& inputs) const override;
    /// Copy the compound excitation parameters to the target model.
    void copyParametersTo(ExciterCompound& target) const;

    /// Rectifier regulation factor.
    double mKc = 0.0;
    /// Field ceiling.
    double mEfdmax = 6.0;
    /// Source ceiling.
    double mVbmax = 4.0;
    /// Lead-lag denominator (seconds).
    double mTb = 0.0;
    /// Lead-lag numerator (seconds).
    double mTc = 0.0;

  private:
    Signal sourceVoltage(const IOdata& inputs) const;
    Signal stabilizingFeedback(const double states[]) const;
    double fieldCeiling() const;
    Coupling mCoupling;
    double mTr = 0.02;
    double mTe = 1.0;
    double make = 1.0;
    double mKf = 0.1;
    double mTf = 1.0;
    double mKp = 0.0;
    double mKi = 0.0;
};
}  // namespace griddyn::exciters
