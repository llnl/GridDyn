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
/** ST7B lead-lag regulator with positive field feedback and moving field limits. */
class ExciterST7B: public detail::StaticExciterDynamics<5> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterST7B(const std::string& name = "exciterST7B_#");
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
    /// Select the ST7 excitation model variant.
    enum class Variant : std::uint8_t { ST7B, ESST7B, ST7C };
    /// Construct the named exciter with the specified variant.
    ExciterST7B(const std::string& name, Variant variant);
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    double inputStepLimit(const IOdata& inputs) const override;
    /// Copy shared parameters to the target ST7 model.
    void copyParametersTo(ExciterST7B& target) const;

    /// Determine whether the specified limiter uses a takeover gate.
    bool usesTakeoverGate(ExciterLimiterSignal signal) const override;

  private:
    Signal takeoverGates(const Signal& signal, const IOdata& inputs, int position) const;
    Signal referenceFeedback(const IOdata& inputs) const;
    const Variant MODEL_VARIANT;
    double mTr = 0.02;
    double mTg = 1.0;
    double mTf = 1.0;
    double mVmax = 1.1;
    double mVmin = 0.9;
    double mKpa = 40.0;
    double mKh = 1.0;
    double mKl = 1.0;
    double mTc = 1.0;
    double mTb = 1.0;
    double mKia = 1.0;
    double mTia = 3.0;
    int mOel = 1;
    int mUel = 1;
};
}  // namespace griddyn::exciters
