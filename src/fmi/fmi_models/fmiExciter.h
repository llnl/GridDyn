/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "fmiMEWrapper.hpp"
#include "griddyn/Exciter.h"
#include <string>

namespace griddyn::fmi {
class FmiMESubModel;
/** class defining an exciter wrapper for an FMU*/
class FmiExciter: public FmiMEWrapper<Exciter> {
  public:
    /// Construct a named FMI excitation model.
    FmiExciter(const std::string& objName = "fmiExciter_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
};

}  // namespace griddyn::fmi
