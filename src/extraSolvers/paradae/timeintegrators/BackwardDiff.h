/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../equations/Equation.h"
#include "../math/PMultiVector.h"
#include "../math/PVector.h"
#include "../math/SMultiVector.h"
#include "../math/SVector.h"
#include "../math/Vector.h"
#include "../solvers/Solver.h"
#include "TimeIntegrator.h"
#include <list>
#include <string>

namespace griddyn::paradae {
/// Supported backward differentiation formula orders.
enum BdfType { BDF_1 = 1, BDF_2 = 2, BDF_3 = 3, BDF_4 = 4, BDF_5 = 5, BDF_6 = 6 };

/// Errors associated with formula selection and implicit step solves.
enum BdfError { BDF_ORDER_NOT_IMPLEMENTED, BDF_FAILED_IMPLICIT_STEP };

class BackwardDiff;

/// Newton solver adapter for the implicit equations of a BDF step.
class Solver_App_BDF: public Solver_App {
    Real tn;
    Real rtol;
    PVector atol;
    PMultiVector tprev;
    PMultiVector xprev;
    PVector dxprev;
    PVector pstate;

    Equation* equation;
    BackwardDiff* bdf;

    PVector dxnext;
    PVector pcoeff;

  public:
    /// Bind the step's history, error tolerances, and derivative storage to the Newton solver.
    Solver_App_BDF(Real rtol,
                   const Vector& atol,
                   Real tn_,
                   const SMultiVector& tprev_,
                   const SMultiVector& xprev_,
                   const Vector& dxprev_,
                   Vector& dxnext_,
                   BackwardDiff* bdf_);
    /// Print the current step data for diagnostics.
    virtual void dump() const;
    /// Evaluate the BDF nonlinear residual and optionally assemble and factor its Jacobian.
    virtual void EvaluateFunAndJac(const Vector& x, Vector& gx, bool require_jac, bool factorize);
    /// Compute the scaled norm of a Newton correction relative to the current iterate.
    virtual Real XNorm(const Vector& dx, const Vector& x) const;
    /// Compute the scaled norm of the BDF residual.
    virtual Real FxNorm(const Vector& fx) const;
    /// Compute the scaled correction norm using the supplied tolerance.
    virtual Real XNorm(const Vector& dx, const Vector& x, Real tol_) const;
    /// Compute the scaled residual norm using the supplied tolerance.
    virtual Real FxNorm(const Vector& fx, Real tol_) const;
};

/// Implicit time integrator using backward differentiation formulas and Newton solves.
class BackwardDiff: public TimeIntegrator {
  protected:
    /// Backward differentiation formula weights on the stored state values.
    SVector BDF_a;
    /// Scaling coefficient on the new derivative.
    Real BDF_b;
    /// Step-specific coefficients used to recover state or derivative values.
    SVector coeff;
    /// Predicted state used to initialize and assess the implicit step.
    SVector x0predicted;
    /// Scale factor on the predictor correction used for the local error estimate.
    Real Cprime;
    /// Jacobian storage selected for the current implicit solve.
    VirtualMatrix* CurrentJacobian;
    /// Whether the method uses fully variable-step coefficients.
    bool fullyvariable;
    /// Whether Newton solves for the derivative instead of the state.
    bool use_dx_as_unknown;

    /// Allocate coefficient and prediction storage for the selected order.
    virtual void InitArray();
    /// Compute BDF coefficients for a fixed step size.
    void ComputeBDFCoeff_FS(Real tn,
                            const SMultiVector& tprev,
                            const SMultiVector& xprev,
                            const Vector& dxprev);
    /// Compute fully variable-step coefficients from the history time points.
    void ComputeBDFCoeff_VS(Real tn,
                            const SMultiVector& tprev,
                            const SMultiVector& xprev,
                            const Vector& dxprev);
    /// Compute variable-step coefficients using the fixed-leading-coefficient form.
    void ComputeBDFCoeff_FLC(Real tn,
                             const SMultiVector& tprev,
                             const SMultiVector& xprev,
                             const Vector& dxprev);

  public:
    BackwardDiff();
    virtual ~BackwardDiff();
    /// Construct a BDF integrator for the given equation, order, and step policy.
    BackwardDiff(int type, Equation* eq, bool do_varstep, bool force_FLC);
    /// Attempt an implicit BDF step and report the nonlinear, root, and error-test outcome.
    RCODE AdvanceStep(DATA_Struct& val, int iter_ref = 0);
    /// Set the refinement ratio from the local error and return whether the error test passed.
    bool EstimateNextStepSize(const Solver_App_BDF& app, const Vector& x1, Real& refinement);
    /// Select the BDF order and load the corresponding formula constants.
    void SetOrder(int type);
    /// Return the selected BDF order.
    inline int GetOrder() { return order; };
    /// Return writable access to the state weights for the BDF formula.
    inline Vector& GetA() { return BDF_a; };
    /// Return the BDF derivative coefficient.
    inline Real GetB() { return BDF_b; };
    /// Return writable access to the coefficients for the current step.
    inline Vector& GetCoeff() { return coeff; };
    /// Check whether the derivative is the unknown in the Newton solve.
    inline bool UseDxAsUnknown() const { return use_dx_as_unknown; };
    /// Return writable access to the Newton unknown selection.
    inline bool& UseDxAsUnknown() { return use_dx_as_unknown; };
    /// Return the method name for the current BDF order.
    virtual std::string GetName();
    /// Print the method coefficients for diagnostics.
    virtual void show();
    /// Return the backward differentiation method family.
    virtual TiType GetType() { return BDF; };
    /// Check whether the formula uses fully variable-step coefficients.
    bool IsFullyVariable() const { return fullyvariable; };
    /// Return writable access to the fully variable-step option.
    bool& IsFullyVariable() { return fullyvariable; };
    /// Return the Jacobian storage for the current BDF step.
    virtual VirtualMatrix* GetCurrentJac() { return CurrentJacobian; };
    /// Select the storage layout used to assemble and factor the step Jacobian.
    virtual void SetDenseMatrix(bool dense_mat_ = true);
    /// Recover the paired state or derivative from the Newton unknown and the stored history.
    void ComputeUnknown(Vector& var,
                        const Vector& unk,
                        const SMultiVector& xprev,
                        const Vector& dxprev);
    /// Recover the paired state or derivative when the history is supplied as views.
    void ComputeUnknown(Vector& var,
                        const Vector& unk,
                        const PMultiVector& xprev,
                        const Vector& dxprev);
    void ComputeBDFCoeff(Real tn,
                         const SMultiVector& tprev,
                         const SMultiVector& xprev,
                         const Vector& dxprev);
};
}  // namespace griddyn::paradae
