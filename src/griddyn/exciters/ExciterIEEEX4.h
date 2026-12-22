/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterRheostat.h"
#include <string>
namespace griddyn::exciters {
/** Filtered Type 4 exciter with proportional, rate-limited rheostat travel. */
class ExciterIEEEX4 final: public ExciterRheostat {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEEX4(const std::string& name = "exciterIEEEX4_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    /// Indicate that this rheostat variant uses filtered voltage.
    bool filteredVoltage() const override { return true; }
};
}  // namespace griddyn::exciters
