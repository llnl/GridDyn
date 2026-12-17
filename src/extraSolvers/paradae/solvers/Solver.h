/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "../math/SVector.h"
#include "../math/VirtualMatrix.h"
#include <cmath>
namespace griddyn::paradae {
/// Provide residuals, Jacobians, and convergence norms to a nonlinear solver.
class Solver_App {
  public:
    /// Whether the next evaluation may update the Jacobian.
    bool update_jacobian;
    Solver_App() { CurrentJacobian = NULL; };
    virtual ~Solver_App() {};
    virtual void
        /// Evaluate the residual and optionally assemble and factor the Jacobian.
        EvaluateFunAndJac(const Vector& x, Vector& fx, bool require_jac, bool factorize) = 0;
    /// Measure a correction against the configured tolerance.
    virtual Real XNorm(const Vector& dx, const Vector& /*x*/) const { return dx.Norm2() / tol; };
    /// Measure a residual against the configured tolerance.
    virtual Real FxNorm(const Vector& fx) const { return XNorm(fx, SVector(fx.GetM(), 0)); };
    /// Measure a correction against a supplied tolerance.
    virtual Real XNorm(const Vector& dx, const Vector& /*x*/, Real tol_) const
    {
        return dx.Norm2() / tol_;
    };
    /// Measure a residual against a supplied tolerance.
    virtual Real FxNorm(const Vector& fx, Real tol_) const
    {
        return XNorm(fx, SVector(fx.GetM(), 0), tol_);
    };
    /// Set the tolerance used by the default norm calculations.
    virtual void SetTol(Real tol_) { tol = tol_; };
    /// Print adapter-specific diagnostic state when implemented.
    virtual void dump() const {};
    /// Return the matrix used by the nonlinear solver.
    VirtualMatrix* GetCurrentJacobian() { return CurrentJacobian; };
    /// Allow a Jacobian refresh on the next residual evaluation.
    void ForceUpdateJacobian() { update_jacobian = true; };

  protected:
    /// Tolerance used to scale corrections and residuals.
    Real tol;
    /// Whether the adapter uses dense Jacobian storage.
    bool dense_mat;
    /// Pointer to the current Jacobian matrix.
    VirtualMatrix* CurrentJacobian;

    // In case no Jacobian provided
    /// Approximate the Jacobian by perturbing the unknowns and optionally factor it.
    void ApproxJacobian(const Vector& x, bool do_facto);
    /// Approximate the Jacobian from a supplied baseline residual and optionally factor it.
    void ApproxJacobian(const Vector& x, const Vector& fx, bool do_facto);
};

/// Base interface for an iterative nonlinear solver.
class Solver {
  protected:
    /// Maximum number of nonlinear iterations.
    int max_iter;

  public:
    virtual ~Solver() {};
    /// Solve through the supplied adapter, updating the vector used as the initial guess.
    virtual int Solve(Solver_App* app, Vector& x) = 0;
};
}  // namespace griddyn::paradae
