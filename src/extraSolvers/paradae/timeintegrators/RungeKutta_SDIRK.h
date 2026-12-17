/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "RungeKutta_Implicit.h"

// class SMultiVector;
namespace griddyn::paradae {
/// Newton adapter for a single stage of a singly diagonally implicit method.
class Solver_App_SDIRK: public Solver_App_IRK {
    int current_step;
    SVector b;

  public:
    /// Bind the time interval, initial state, tolerances, and integrator to the stage adapter.
    Solver_App_SDIRK(Real rtol,
                     const Vector& atol,
                     Real t_,
                     Real dt_,
                     const Vector& x0_,
                     RungeKutta_Implicit* rk_);
    /// Select the next stage and use earlier derivatives to construct its starting state.
    void SetSolverStep(int i, SMultiVector& allK, const Vector& x0);
    virtual ~Solver_App_SDIRK() {};
    virtual void
        /// Evaluate one stage residual and optionally assemble or factor its Jacobian.
        EvaluateFunAndJac(const Vector& allK, Vector& gx, bool require_jac, bool factorize);
};

/// Singly diagonally implicit Runge–Kutta integrator that solves the stages in order.
class RungeKutta_SDIRK: public RungeKutta_Implicit {
  protected:
    /// Allocate previous-stage storage and the single-stage Jacobian.
    virtual void InitArray();

  public:
    /// Construct a singly diagonally implicit integrator for the equation and step policy.
    RungeKutta_SDIRK(Equation* eq, bool varstep = false);
    /// Choose dense or sparse storage for the single-stage Jacobian.
    virtual void SetDenseMatrix(bool dense_mat_ = true);
    /// Create the single-stage Newton adapter for the given step.
    virtual Solver_App_RK* BuildSolverApp(Real t, Real dt, const Vector& x0);
    /// Solve for each stage derivative in order, using the previously solved stages.
    virtual bool SolveInnerSteps(Real t, Real used_dt, const Vector& x0, SMultiVector& allK);
    virtual ~RungeKutta_SDIRK() {};
};
}  // namespace griddyn::paradae
