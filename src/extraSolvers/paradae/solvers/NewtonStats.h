/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "../math/SVector.h"
#include "mpi.h"
#include <list>
#include <map>

namespace griddyn::paradae {
/// Index Newton solve statistics by sequential step or XBraid iteration and level.
enum NSType { sequential, braid };

/// Accumulate iteration counts for nonlinear solves and report summary statistics.
class NewtonStats {
    int iter;
    int level;
    int step;
    int max_iter;
    int max_level;
    MPI_Comm comm;
    Real GlobalStats_Seq();
    Real GlobalStats_Braid();

  public:
    /// Indexing mode used for new observations.
    NSType type;
    /// Iteration counts grouped by step for sequential integration.
    std::map<int, std::list<int>> map1;
    /// Iteration counts grouped by XBraid iteration and level.
    std::map<std::pair<int, int>, std::list<int>> map2;
    NewtonStats(): iter(0), level(0), step(0), max_iter(0), max_level(0), type(sequential) {};
    /// Create an empty statistics collector for the selected indexing mode.
    NewtonStats(NSType t): iter(0), level(0), step(0), max_iter(0), max_level(0), type(t) {};
    /// Set the MPI communicator used to combine statistics.
    void SetMPIComm(MPI_Comm comm_) { comm = comm_; };
    /// Select the indexing mode for newly recorded solves.
    void SetType(NSType t) { type = t; };
    /// Advance the sequential step index.
    void SetNextStep() { step++; };
    // void SetIL(int i, int
    // lvl){iter=i;level=lvl;max_iter=(i<max_iter)?i:max_iter;max_level=(lvl<max_level)?lvl:max_level;};
    /// Set the current XBraid iteration and level.
    void SetIL(int i, int lvl);
    /// Record the number of Newton iterations for the current integration context.
    void Add(int nbiter);
    /// Compute the global average Newton iterations per solve.
    Real GlobalStats();
    /// Compute minimum, average, and maximum counts for each sequential step.
    void PerStepStats(SVector& min_, SVector& avg_, SVector& max_);
    /// Summarize Newton iterations and solve counts for each XBraid iteration.
    void PerIterStats(SVector& min_, SVector& avg_, SVector& max_, SVector& nbcalls);
    /// Summarize Newton iterations and solve counts for each XBraid level.
    void PerLevelStats(SVector& min_, SVector& avg_, SVector& max_, SVector& nbcalls);
    /// Print the accumulated Newton statistics.
    void ShowStats();
};

extern NewtonStats newton_stats;
}  // namespace griddyn::paradae
