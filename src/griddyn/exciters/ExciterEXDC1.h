/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "ExciterBlockDynamics.h"
#include "utilities/Saturation.h"
#include <string>

namespace griddyn::exciters {
/** PSLF EXDC1, including the optional second rate-feedback lag TF2.
 * States are sensed voltage, lead-lag memory, regulator, internal field,
 * rate feedback, and the second feedback lag. Zero-time blocks are bypassed.
 */
class ExciterEXDC1 final: public detail::ExciterBlockDynamics<6> {
  public:
    /// Create a PSLF EXDC1 exciter.
    /// \param name GridDyn object name.
    explicit ExciterEXDC1(const std::string& name = "exdc1_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void set(std::string_view parameterName,
             double value,
             units::unit unit = units::defunit) override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;

  protected:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;

  private:
    double mTr = 0.0;
    double mKa = 40.0;
    double mTa = 0.1;
    double mTb = 0.0;
    double mTc = 0.0;
    double make = 1.0;
    double mTe = 0.5;
    double mKf = 0.05;
    double mTf1 = 1.0;
    double mTf2 = 0.0;
    double mE1 = 2.2;
    double mSe1 = 0.1;
    double mE2 = 3.5;
    double mSe2 = 0.4;
    double mEffectiveMaximum = 10.0;
    double mEffectiveMinimum = -10.0;
    utilities::Saturation mSaturation{utilities::Saturation::SaturationType::CUTOFF_QUADRATIC};
};
}  // namespace griddyn::exciters
