/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterIEEET4.h"
#include <string>
namespace griddyn::exciters {
/** PSLF DC4 rheostat exciter with the published rotor-speed multiplier. */
class ExciterEXDC4 final: public ExciterIEEET4 {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXDC4(const std::string& name = "exciterEXDC4_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::exciters
