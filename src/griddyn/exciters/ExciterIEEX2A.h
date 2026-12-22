/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "ExciterIEEEX2.h"
#include <string>

namespace griddyn::exciters {
/** IEEE Type 2A exciter: field-loop damping and a nonnegative field integrator. */
class ExciterIEEX2A final: public ExciterIEEEX2 {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEX2A(const std::string& name = "exciterIEEX2A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;

  protected:
    /// Indicate that this variant uses field feedback.
    bool fieldFeedbackVariant() const override { return true; }
};
}  // namespace griddyn::exciters
