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

namespace griddyn::exciters {
/** Shared AC3 field, rectifier, self-excitation, and nonlinear damping blocks. */
class ExciterAC3Base: public detail::ExciterBlockDynamics<5> {
  public:
    const ModelDescription& getModelDescription() const override;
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
    /// Construct an excitation model with the supplied object name.
    explicit ExciterAC3Base(const std::string& name);
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    /// Indicate whether the updated AC3 variant is active.
    virtual bool updatedVariant() const = 0;
    /// Evaluate the lower regulator input limit from the field feedback.
    virtual Signal minimumRegulatorInput(const Signal& field) const = 0;
    /// Return the minimum field voltage.
    virtual double minimumFieldVoltage() const = 0;
    /// Return the maximum field value.
    virtual double maximumFieldValue() const = 0;
    /// Copy shared AC3 parameters into another AC3 model.
    void copyParametersTo(ExciterAC3Base& target) const;

  private:
    struct Diagram {
        Evaluation mEquations;
        Signal mFeedback;
        Signal mFieldCurrent;
    };
    Diagram diagram(const IOdata& inputs, const double states[]) const;
    Signal fieldUpperBound(const IOdata& inputs) const;
    Signal fieldFeedback(const Signal& field, const IOdata& inputs) const;
    Signal nonlinearFeedback(const Signal& fieldOutput) const;
    double solveFieldVoltage(double output, double fieldCurrent, double speed) const;

    double mTr = 0.02;
    double mTb = 0.0;
    double mTc = 0.0;
    double mTe = 1.0;
    double mKr = 1.0;
    double mKf = 0.1;
    double mTf = 1.0;
    double mKn = 0.05;
    double mEfdn = 1.0;
    double mKc = 0.1;
    double mKd = 0.0;
    double make = 1.0;
    double mE1 = 2.0;
    double mSe1 = 0.0;
    double mE2 = 3.0;
    double mSe2 = 0.0;
    bool mSpeedMultiplier = false;
    utilities::Saturation mSaturation{utilities::Saturation::SaturationType::CUTOFF_QUADRATIC};
};
}  // namespace griddyn::exciters
