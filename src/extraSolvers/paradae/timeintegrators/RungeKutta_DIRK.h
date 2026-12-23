/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "RungeKutta_Implicit.h"
namespace griddyn::paradae {
/// Newton adapter for a coupled system with a block lower-triangular stage Jacobian.
class Solver_App_DIRK: public Solver_App_IRK {
  public:
    /// Bind the current time interval, initial state, tolerances, and diagonal method.
    Solver_App_DIRK(Real rtol,
                    const Vector& atol,
                    Real t_,
                    Real dt_,
                    const Vector& x0_,
                    RungeKutta_Implicit* rk_);
    virtual ~Solver_App_DIRK() {};
    virtual void
        /// Evaluate the stage residuals and assemble the lower-triangular blocks as requested.
        EvaluateFunAndJac(const Vector& allK, Vector& gx, bool require_jac, bool factorize);
};

/// Diagonally implicit Runge–Kutta method with a block lower-triangular Jacobian.
class RungeKutta_DIRK: public RungeKutta_Implicit {
  protected:
    /// Allocate previous-stage storage and the block Jacobian.
    virtual void InitArray();

  public:
    /// Construct a diagonally implicit integrator for the equation and step policy.
    RungeKutta_DIRK(Equation* eq, bool varstep = false);
    /// Choose dense or sparse storage for each Jacobian block.
    virtual void SetDenseMatrix(bool dense_mat_ = true);
    /// Create the block-triangular Newton adapter for the given step.
    virtual Solver_App_RK* BuildSolverApp(Real t, Real dt, const Vector& x0);
    virtual ~RungeKutta_DIRK() {};
};
}  // namespace griddyn::paradae
