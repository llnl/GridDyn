/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "RungeKutta.h"
namespace griddyn::paradae {
/// Base class for explicit Runge-Kutta time integrators.
class RungeKutta_Explicit: public RungeKutta {
  public:
    /// Construct the integrator for the supplied equation, with optional variable time stepping.
    RungeKutta_Explicit(Equation* eq, bool varstep);
    ~RungeKutta_Explicit() {};
    virtual bool SolveInnerSteps(Real t, Real used_dt, const Vector& x0, SMultiVector& allK);
};
}  // namespace griddyn::paradae
