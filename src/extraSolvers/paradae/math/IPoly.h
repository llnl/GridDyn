/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "DenseMatrix.h"
#include "PMultiVector.h"
#include "Vector.h"

namespace griddyn::paradae {
/// Interpolate a trajectory and its derivatives for event location inside a step.
class IPoly {
    // y values and associated times
    PMultiVector tyy;
    PMultiVector yy;
    // yp values and associated times
    PMultiVector typ;
    PMultiVector yp;
    // Vandermonde Matrix
    DenseMatrix M;
    bool is_built;
    int nyy, nyp;
    int nx;
    Real min_time, max_time;

  public:
    /// Build an interpolant from the supplied state samples and their times.
    IPoly(const PMultiVector& tyy_, const PMultiVector& yy_);
    /// Build an interpolant using state samples and additional derivative constraints.
    IPoly(const PMultiVector& tyy_,
          const PMultiVector& yy_,
          const PMultiVector& typ_,
          const PMultiVector yp_);
    /// Assemble interpolation coefficients from the sample data.
    void Build();
    /// Evaluate the interpolated state at the requested time.
    void GetValueY(Real t, Vector& y);
    /// Evaluate the derivative of the interpolated state at the requested time.
    void GetValueDY(Real t, Vector& yp);
    /// Return the number of components in each interpolated state.
    inline int GetXSize() { return nx; };
};
}  // namespace griddyn::paradae
