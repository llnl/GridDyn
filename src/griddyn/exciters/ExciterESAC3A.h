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
    /// Construct an excitation model with the supplied object name.
    explicit ExciterESAC3A(const std::string& name = "exciterESAC3A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    /// Identify this model as the updated AC3 variant.
    bool updatedVariant() const override { return true; }
    /// Return the minimum regulator input for the ESAC3A variant.
    Signal minimumRegulatorInput(const Signal& /*field*/) const override
    {
        return detail::constantSignal<5>(-std::numeric_limits<double>::infinity());
    }
    /// Return the lower exciter field voltage bound.
    double minimumFieldVoltage() const override { return mVfemin; }
    /// Return the upper exciter field value bound.
    double maximumFieldValue() const override { return mVfemax; }

  private:
    double mVfemin = 0.0;
    double mVfemax = 9999.0;
};
}  // namespace griddyn::exciters
