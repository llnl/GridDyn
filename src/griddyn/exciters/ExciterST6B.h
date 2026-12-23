/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "StaticExciterDynamics.h"
#include <cstdint>
#include <string>
#include <string_view>

namespace griddyn::exciters {
/** ST6B PID regulator, inner field loop, current limit, and potential-fed output. */
class ExciterST6B final: public detail::StaticExciterDynamics<5> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterST6B(const std::string& name = "exciterST6B_#");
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
    double inputStepLimit(const IOdata& inputs) const override;

    /// Determine whether the specified limiter uses a takeover gate.
    bool usesTakeoverGate(ExciterLimiterSignal signal) const override
    {
        return signal == ExciterLimiterSignal::UNDER;
    }

  private:
    Signal voltageError(const IOdata& inputs, const double states[]) const;
    double mTr = 0.02;
    double mKpa = 18.038;
    double mKia = 45.094;
    double mKda = 0.0;
    double mTda = 0.1;
    double mVamax = 4.81;
    double mVamin = -3.85;
    double mKff = 1.0;
    double mKm = 1.0;
    double mKcl = 1.0577;
    double mKlr = 17.33;
    double mIlr = 4.164;
    double mKg = 1.0;
    double mTg = 0.02;
    double mTs = 0.0;
    int mOel = 1;
    int mVrmult = 1;
};
}  // namespace griddyn::exciters
