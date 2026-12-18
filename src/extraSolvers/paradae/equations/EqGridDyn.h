/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/MapParam.h"
#include "Equation_DAE_full.h"
#include <memory>
#include <vector>
namespace griddyn {
class GridDynSimulation;
class SolverMode;
}  // namespace griddyn

using namespace std;
namespace griddyn::paradae {
/** @brief class that connects ParaDAE and GridDyn
 */
class EquationGridDyn: public Equation_DAE_full {
    griddyn::GridDynSimulation* gds;

  public:
    // EquationGridDyn specific
    /// Integrate a GridDyn simulation using the specified solver mode, state, and event records.
    EquationGridDyn(Real t0_,
                    Real Tmax_,
                    int N_unistep_,
                    griddyn::GridDynSimulation* gds_,
                    const Vector& y0_,
                    griddyn::SolverMode* mode_,
                    vector<double>& discontinuities,
                    vector<int>& rootsfound);
    /// Load a GridDyn simulation and construct equation settings from a parameter map.
    static EquationGridDyn Default(const MapParam& param);
    griddyn::SolverMode* mode;  //!< to the SolverMode

    // Redefinition of inherited virtual methods
    /// Evaluate GridDyn's residual for the supplied solver state and derivative.
    virtual void function(const Real t,
                          const Vector& y,
                          const Vector& dy,
                          const Vector& state,
                          Vector& Fydy);
    /// Assemble the GridDyn Jacobian with the specified derivative scaling.
    virtual void jacobian_ypcdy(const Real t,
                                const Vector& y,
                                const Vector& dy,
                                const Vector& state,
                                const Real cj,
                                Matrix& J);
    /// Initialize the GridDyn equation state at the requested time.
    virtual void init(const Real t, Vector& y);
    /// Evaluate GridDyn's event indicators for the supplied state.
    virtual void root_functions(const Real t,
                                const Vector& y,
                                const Vector& dy,
                                const Vector& state,
                                Vector& rv);
    /// Apply GridDyn events at the detected crossing and update the integrated state.
    virtual void root_action(const Real troot, Vector& yroot, Vector& dyroot, const Vector& iroot);
    virtual ~EquationGridDyn() {};
};

}  // namespace griddyn::paradae
