/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "../math/Vector.h"
#include "Solver.h"

namespace griddyn::paradae {
/// Failure modes for the linear search.
enum LsError { LS_NOT_CONVERGED, LS_INF_NAN };

/// Backtracking search for a step that reduces the scaled residual.
class LinearSearch: Solver {
    static constexpr int max_iter_int = 100;

  public:
    LinearSearch() {};
    /// Construct a search with a maximum iteration count.
    LinearSearch(int max_iter_);
    /// Update the supplied iterate using the residual and Jacobian provided by the solver adapter.
    int Solve(Solver_App* app, Vector& x);
};
}  // namespace griddyn::paradae
