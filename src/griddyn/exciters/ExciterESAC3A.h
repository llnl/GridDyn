/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterAC3.h"
#include <limits>
#include <string>

namespace griddyn::exciters {
/** IEEE AC3A exciter with UEL takeover, a VE floor, and a VFE current ceiling. */
class ExciterESAC3A final: public ExciterAC3Base {
  public:
    explicit ExciterESAC3A(const std::string& name = "exciterESAC3A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    bool updatedVariant() const override { return true; }
    Signal minimumRegulatorInput(const Signal& /*field*/) const override
    {
        return detail::constantSignal<5>(-std::numeric_limits<double>::infinity());
    }
    double minimumFieldVoltage() const override { return mVfemin; }
    double maximumFieldValue() const override { return mVfemax; }

  private:
    double mVfemin = 0.0;
    double mVfemax = 9999.0;
};
}  // namespace griddyn::exciters
