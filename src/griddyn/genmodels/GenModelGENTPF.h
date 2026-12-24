/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "GenModelGENTPJ.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <string>

namespace griddyn::genmodels {
/** WECC Type-F machine: Type-J rotor equations with zero armature-current saturation correction. */
class GenModelGENTPF final: public GenModelGENTPJ {
  public:
    /// Create a WECC Type-F generator model.
    /// \param name GridDyn object name.
    explicit GenModelGENTPF(const std::string& name = "gentpf_#"): GenModelGENTPJ(name) {}
    const ModelDescription& getModelDescription() const override
    {
        static const auto description = ModelDescription::define<GenModelGENTPF>(
            "GenModelGENTPF",
            &GenModelGENTPJ::getModelDescription(),
            {parameter(
                 {"rcomp"}, &GenModelGENTPF::mRcomp, units::one, "Voltage compensation resistance"),
             parameter(
                 {"xcomp"}, &GenModelGENTPF::mXcomp, units::one, "Voltage compensation reactance"),
             parameter({"accel"},
                       &GenModelGENTPF::mAccel,
                       units::one,
                       "Initialization acceleration factor")});
        return description;
    }
    void set(std::string_view parameter, double value, units::unit unit = units::defunit) override
    {
        if (parameter == "kis" && value != 0.0) {
            throw InvalidParameterValue("GENTPF requires zero Kis");
        }
        if (!isSetHandled(getModelDescription().trySet(*this, parameter, value, unit))) {
            GenModelGENTPJ::set(parameter, value, unit);
        }
    }
    CoreObject* clone(CoreObject* object = nullptr) const override
    {
        auto* copied = cloneBase<GenModelGENTPF, GenModelGENTPJ>(this, object);
        if (copied != nullptr) {
            copied->mRcomp = mRcomp;
            copied->mXcomp = mXcomp;
            copied->mAccel = mAccel;
        }
        return copied == nullptr ? object : copied;
    }

  private:
    double mRcomp = 0.0;
    double mXcomp = 0.0;
    double mAccel = 1.0;
};
}  // namespace griddyn::genmodels
