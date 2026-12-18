/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "Solver.h"

namespace griddyn::paradae {
/// Non-convergence and invalid-value errors from the Newton solver.
enum NwtError { NEWTON_NOT_CONVERGED, NEWTON_INF_NAN };

/// Newton iteration for a residual and Jacobian supplied by a solver adapter.
class Newton: Solver {
    Real tol;
    bool newton_always_update_jac;

  public:
    Newton()
    {
        tol = -1;
        newton_always_update_jac = false;
    };
    /// Set the iteration limit, convergence tolerance, and Jacobian update policy.
    Newton(int max_iter_, Real tol_ = -1, bool update = false);
    /// Update the initial guess in place and return the iteration count on convergence.
    int Solve(Solver_App* app, Vector& x);
};
}  // namespace griddyn::paradae
