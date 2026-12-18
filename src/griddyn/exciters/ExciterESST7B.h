/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterST7B.h"
#include <string>
namespace griddyn::exciters {
/** PSLF ST7B variant with an explicit firing-control time constant. */
class ExciterESST7B final: public ExciterST7B {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterESST7B(const std::string& name = "exciterESST7B_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::exciters
