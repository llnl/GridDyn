/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "ExciterST5B.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelDescription.h"
#include <string>

namespace griddyn::exciters {
/** Ten-parameter URST5T: two limited lead-lags and a voltage-limited firing lag.
 * Rectifier loading KC*IFD is subtracted after the firing-control state.
 * The unused ST5B limiter-filter slots are retained with zero derivatives.
 */
class ExciterURST5T final: public ExciterST5B {
  public:
    /// Create a PSLF URST5T exciter.
    /// \param name GridDyn object name.
    explicit ExciterURST5T(const std::string& name = "urst5t_#"): ExciterST5B(name)
    {
        mUrst5t = true;
    }
    const ModelDescription& getModelDescription() const override
    {
        static const auto description =
            ModelDescription::define<ExciterURST5T>("ExciterURST5T",
                                                    &ExciterST5B::getModelDescription(),
                                                    {});
        return description;
    }
    CoreObject* clone(CoreObject* object = nullptr) const override
    {
        auto* copied = cloneBase<ExciterURST5T, ExciterST5B>(this, object);
        return copied == nullptr ? object : copied;
    }
};
}  // namespace griddyn::exciters
