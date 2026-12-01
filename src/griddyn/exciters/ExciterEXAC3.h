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
    explicit ExciterEXAC3(const std::string& name = "exciterEXAC3_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;

  protected:
    bool updatedVariant() const override { return false; }
    Signal minimumRegulatorInput(const Signal& field) const override;
    double minimumFieldVoltage() const override { return 0.0; }
    double maximumFieldValue() const override { return mVfemax; }

  private:
    double mKlv = 0.1;
    double mVlv = 0.0;
    double mVfemax = 9999.0;
};
}  // namespace griddyn::exciters
