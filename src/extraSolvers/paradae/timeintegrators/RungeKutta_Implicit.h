/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../math/PVector.h"
#include "../math/SMultiVector.h"
#include "RungeKutta.h"
namespace griddyn::paradae {
class RungeKutta_Implicit;

/// Newton adapter for the coupled stages of a fully implicit Runge–Kutta step.
class Solver_App_IRK: public Solver_App_RK {
  protected:
    Real tn,  //!< End time of the attempted step.
        dt;  //!< Length of the attempted step.
    /// View of the continuous state at the start of the step.
    PVector x0;
    /// Coupling coefficients used to reconstruct stage states.
    DenseMatrix rk_A;
    /// View of the stage time fractions.
    PVector rk_c;
    /// Equation evaluated at each stage.
    Equation* equation;

  public:
    /// Bind the time interval, initial state, tolerances, and integrator to the Newton solve.
    Solver_App_IRK(Real rtol,
                   const Vector& atol,
                   Real tn_,
                   Real dt_,
                   const Vector& x0_,
                   RungeKutta_Implicit* rk_);
    virtual ~Solver_App_IRK();
    virtual void
        /// Evaluate the coupled stage residual and optionally assemble and factor its Jacobian.
        EvaluateFunAndJac(const Vector& allK, Vector& gx, bool require_jac, bool factorize);
    /// Print the stage and solver data used for diagnostics.
    virtual void dump() const;
};

/// Runge–Kutta integrator that solves implicit stage equations with Newton iteration.
class RungeKutta_Implicit: public RungeKutta {
  protected:
    /// Matrix storage for the implicit stage Jacobian.
    VirtualMatrix* CurrentJacobian;
    /// Allocate the stage history and Jacobian storage.
    virtual void InitArray();

  public:
    /// Stage derivatives retained from the previous step attempt.
    SMultiVector allK_previous;
    /// Construct an implicit method for the given equation and step policy.
    RungeKutta_Implicit(Equation* eq, bool varstep);
    virtual ~RungeKutta_Implicit();
    virtual bool SolveInnerSteps(Real t, Real used_dt, const Vector& x0, SMultiVector& allK);
    virtual Solver_App_RK* BuildSolverApp(Real t, Real dt, const Vector& x0);
    /// Return the matrix used to assemble and factor the current stage Jacobian.
    virtual VirtualMatrix* GetCurrentJac() { return CurrentJacobian; };
    virtual void SetDenseMatrix(bool dense_mat_ = true);
};
}  // namespace griddyn::paradae
