/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterIEEET5.h"
#include <string>
namespace griddyn::exciters {
/** IEET5A lag regulator, initial-voltage fast contacts, and field-output limits. */
class ExciterIEET5A final: public ExciterIEEET5 {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEET5A(const std::string& name = "exciterIEET5A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    /// Indicate that the regulator is realized as a lag.
    bool lagRegulator() const override { return true; }
};
}  // namespace griddyn::exciters
