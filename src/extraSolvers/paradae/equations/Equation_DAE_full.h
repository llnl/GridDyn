/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Equation_DAE.h"

namespace griddyn::paradae {
/// Fully implicit DAE whose time derivatives are computed by a coupled solve.
class Equation_DAE_full: public Equation_DAE {
  public:
    // Redefinition of inherited virtual methods
    virtual ~Equation_DAE_full() {};
    /// Reject direct derivative evaluation because the derivatives are coupled to the residual.
    virtual void
        Get_dy_from_y(Real /*t*/, const Vector& /*y*/, const Vector& /*state*/, Vector& /*dy*/)
    {
        abort();
    };
};
}  // namespace griddyn::paradae
