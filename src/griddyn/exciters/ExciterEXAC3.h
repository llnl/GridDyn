/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterAC3.h"
#include <string>

namespace griddyn::exciters {
/** IEEE AC3 exciter with a minimum-excitation error gate before its regulator. */
class ExciterEXAC3 final: public ExciterAC3Base {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXAC3(const std::string& name = "exciterEXAC3_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;

  protected:
    /// Identify this model as the original AC3 variant.
    bool updatedVariant() const override { return false; }
    /// Compute the lower regulator input bound from the field signal.
    Signal minimumRegulatorInput(const Signal& field) const override;
    /// Return the minimum field voltage.
    double minimumFieldVoltage() const override { return 0.0; }
    /// Return the upper field value bound.
    double maximumFieldValue() const override { return mVfemax; }

  private:
    double mKlv = 0.1;
    double mVlv = 0.0;
    double mVfemax = 9999.0;
};
}  // namespace griddyn::exciters
