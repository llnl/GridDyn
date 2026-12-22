/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../equations/Equation.h"
#include "../math/DenseMatrix.h"
#include "../math/SMultiVector.h"
#include "../math/SVector.h"
#include "../math/Vector.h"
#include "../solvers/Solver.h"
#include "../timeintegrators/TimeIntegrator.h"
#include <list>
namespace griddyn::paradae {
class RungeKutta;

/// Nonlinear solver adapter for Runge–Kutta stage equations.
class Solver_App_RK: public Solver_App {
  protected:
    /// Relative convergence tolerance for stage solves.
    Real rtol;
    /// Absolute component tolerances used to scale Newton errors.
    SMultiVector atol;
    /// View of the discrete state for stage evaluations.
    PVector pstate;

  public:
    /// Bind the error tolerances and initial state to the integration method.
    Solver_App_RK(Real rtol_, const Vector& atol_, const Vector& x0_, RungeKutta* rk_);
    virtual ~Solver_App_RK() {};
    /// Compute the scaled norm of a Newton correction for the stage variables.
    virtual Real XNorm(const Vector& dx, const Vector& x) const;
    /// Compute the scaled norm of the stage residual.
    virtual Real FxNorm(const Vector& fx) const;
    /// Compute the correction norm with an explicit tolerance.
    virtual Real XNorm(const Vector& dx, const Vector& x, Real tol_) const;
    /// Compute the residual norm with an explicit tolerance.
    virtual Real FxNorm(const Vector& fx, Real tol_) const;
    /// Provide the hook for implicit subclasses to assemble stage residuals and Jacobians.
    virtual void EvaluateFunAndJac(const Vector& /*allK*/,
                                   Vector& /*gx*/,
                                   bool /*require_jac*/,
                                   bool /*factorize*/)
    {
        abort();
    };
};

/// Common implementation for explicit and implicit Runge–Kutta time integration.
class RungeKutta: public TimeIntegrator {
  protected:
    /// Butcher tableau coefficients coupling stage derivatives.
    DenseMatrix rk_A;
    /// Stage weights for the primary step solution.
    SVector rk_b;
    /// Difference weights used to estimate the local error of the embedded method.
    SVector rk_binf;
    /// Stage time fractions within the current step.
    SVector rk_c;
    /// Nonlinear solver adapter for implicit stage calculations.
    Solver_App_RK* app;

  public:
    RungeKutta();
    ~RungeKutta() {};
    /// Configure the equation and step-size policy for a Runge–Kutta integrator.
    RungeKutta(Equation* eq, bool varstep = false);
    /// Attempt a step by evaluating the stages, checking the local error, and handling roots.
    RCODE AdvanceStep(DATA_Struct& val, int iter_ref = 0);
    /// Estimate the local error from the embedded weights and suggest a step refinement.
    bool EstimateNextStepSize(const Vector& x0,
                              const Vector& x1,
                              const SMultiVector& allK,
                              const Real& used_dt,
                              Real& refinement);

    /// Compute the stage derivatives for the given start time, step size, and initial state.
    virtual bool SolveInnerSteps(Real t, Real used_dt, const Vector& x0, SMultiVector& allK) = 0;
    /// Create the nonlinear solver adapter for the current integration step.
    virtual Solver_App_RK* BuildSolverApp(Real t, Real dt, const Vector& x0);
    /// Write the Butcher tableau to the diagnostic stream.
    virtual void show();
    /// Return the Runge–Kutta method family.
    virtual TiType GetType() { return RK; };

    // Accessors
    /// Return writable access to the stage coupling coefficients.
    inline DenseMatrix& GetA() { return rk_A; };
    /// Return writable access to the primary stage weights.
    inline Vector& GetB() { return rk_b; };
    /// Return writable access to the embedded error weights.
    inline Vector& GetBinf() { return rk_binf; };
    /// Return writable access to the stage time fractions.
    inline Vector& GetC() { return rk_c; };
};
}  // namespace griddyn::paradae
