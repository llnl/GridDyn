/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ExciterBlockDynamics.h"
#include "utilities/Saturation.h"
#include <string>

namespace griddyn::exciters {
/** Modified IEEE Type 1 with rate feedback from the saturated field loop. */
class ExciterIEET1A final: public detail::ExciterBlockDynamics<3> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEET1A(const std::string& objName = "exciterIEET1A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    Signal feedback(const Signal& field) const;
    struct Parameters {
        double Ke = 1.0;
        double Te = 0.75;
        double Kf = 0.03;
        double Tf = 1.0;
        double Efdmin = 0.0;
        double E1 = 2.6;
        double Se1 = 0.0;
        double Efdmax = 4.0;
        double Se2 = 0.0;
    } params;
    double effectiveKe = 1.0;
    double effectiveVrmin = 0.0;
    double effectiveVrmax = 0.0;
    utilities::Saturation saturation{utilities::Saturation::SaturationType::NONE};
};

/** Modified Type AC1 with rate feedback from the rectified EFD output. */
class ExciterEXAC1A final: public detail::ExciterBlockDynamics<5> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXAC1A(const std::string& objName = "exciterEXAC1A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    Signal exciterFeedback(const Signal& field, const IOdata& inputs) const;
    Signal fieldVoltage(const Signal& field, const IOdata& inputs) const;
    struct Parameters {
        double Tr = 0.0;
        double Tb = 0.0;
        double Tc = 0.0;
        double Te = 0.8;
        double Kf = 0.03;
        double Tf = 1.0;
        double Kc = 0.2;
        double Kd = 0.38;
        double Ke = 1.0;
        double E1 = 2.77;
        double Se1 = 0.0;
        double E2 = 3.69;
        double Se2 = 0.0;
    } params;
    double effectiveVrmax = 0.0;
    utilities::Saturation saturation{utilities::Saturation::SaturationType::NONE};
};

/** Transformer-fed exciter with regulator feedback and terminal-voltage-scaled field limits. */
class ExciterBBSEX1 final: public detail::ExciterBlockDynamics<3> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterBBSEX1(const std::string& objName = "exciterBBSEX1_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    static Signal terminalVoltage(const IOdata& inputs);
    struct Parameters {
        double Tf = 0.02;
        double T1 = 5.5;
        double T2 = 1.22;
        double T3 = 0.01;
        double T4 = 0.01;
        double Efdmax = 4.42;
        double Efdmin = 0.0;
        int signalSwitch = 0;
    } params;
    double effectiveVrmax = 0.0;
    double effectiveEfdmax = 0.0;
};
}  // namespace griddyn::exciters
