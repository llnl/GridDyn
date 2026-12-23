/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterCompound.h"
#include <string>
namespace griddyn::exciters {
/** IEEE ST2 with additive compound-source excitation. */
class ExciterEXST2 final: public ExciterCompound {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXST2(const std::string& name = "exciterEXST2_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::exciters
