/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterCompound.h"
#include <string>
namespace griddyn::exciters {
/** IEEE Type 3 with a source-voltage limit ahead of the regulator summation. */
class ExciterIEEEX3 final: public ExciterCompound {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEEX3(const std::string& name = "exciterIEEEX3_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::exciters
