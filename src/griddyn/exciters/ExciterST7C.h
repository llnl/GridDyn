/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterST7B.h"
#include <string>
namespace griddyn::exciters {
/** ST7C adds the thyristor firing lag and exports the limited reference VFB. */
class ExciterST7C final: public ExciterST7B {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterST7C(const std::string& name = "exciterST7C_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::exciters
