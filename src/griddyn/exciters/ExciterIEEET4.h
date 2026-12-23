/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterRheostat.h"
#include <string>
namespace griddyn::exciters {
/** IEEE Type 4 rheostat exciter with a voltage-error deadband. */
class ExciterIEEET4: public ExciterRheostat {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEET4(const std::string& name = "exciterIEEET4_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    /// Indicate that this rheostat variant uses unfiltered voltage.
    bool filteredVoltage() const override { return false; }
};
}  // namespace griddyn::exciters
