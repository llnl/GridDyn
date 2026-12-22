/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../math/SVector.h"
#include "def.h"
#include "mpi.h"
#include <cstring>
#include <map>
#include <string>

namespace griddyn::paradae {

#ifndef TIMER_INTRUSION  // 0->global 1->init,run,out 2->feval,jaceval,facto,solve
#    define TIMER_INTRUSION 1
#endif  // ___W_GRIDDYN_GRIDDYN_SRC_EXTRASOLVERS_PARADAE_COMMON_TIMER_H_

#ifdef TIMER_BRAID
#    if TIMER_INTRUSION < 1
#        undef TIMER_INTRUSION
#        define TIMER_INTRUSION 1
#    endif
#endif  // ___W_GRIDDYN_GRIDDYN_SRC_EXTRASOLVERS_PARADAE_COMMON_TIMER_H_

#ifdef TIMER_GRIDDYN
#    if TIMER_INTRUSION < 1
#        undef TIMER_INTRUSION
#        define TIMER_INTRUSION 1
#    endif
#endif  // ___W_GRIDDYN_GRIDDYN_SRC_EXTRASOLVERS_PARADAE_COMMON_TIMER_H_

/// Maximum number of named timing entries reserved by the timer.
inline constexpr int MAX_NTIME = 100;

/// Elapsed wall time accumulated under one name.
class TimedElem {
    std::string name;
    bool is_started;
    Real start_time;
    Real cumul_time;

  public:
    TimedElem(): name(""), is_started(false), start_time(0), cumul_time(0) {};
    /// Construct a named timer with no accumulated time.
    TimedElem(std::string mName): name(mName), is_started(false), start_time(0), cumul_time(0) {};
    /// Start measuring elapsed wall time, optionally updating the display name.
    void Start(std::string mName = "");
    /// Stop the current interval and add it to the accumulated time.
    void Stop();
    /// Return accumulated seconds including any currently running interval.
    Real GetTime() { return cumul_time + ((is_started) ? MPI_Wtime() - start_time : 0); };
    /// Return the display name used in the timing report.
    std::string GetName() { return name; };
};

/// Manage named timing entries and collect results on an MPI communicator.
class Timer: public std::map<std::string, int> {
    MPI_Comm comm;
    int mpi_rank;
    int mpi_size;
    int nb_elems;
    TimedElem elems[MAX_NTIME];
    int depends_on[MAX_NTIME];
    int depth[MAX_NTIME];
    int max_depth;
    SVector min_t, avg_t, max_t;
    unsigned int sstr;

    void Gather();

  public:
    Timer(): mpi_rank(0), mpi_size(1), nb_elems(0), sstr(0) {};
    /// Create a timer associated with the specified communicator.
    Timer(MPI_Comm comm_);
    /// Change the communicator used for timing reports.
    void SetComm(MPI_Comm comm_);
    /// Start a named timer, with optional display name and dependency.
    void Start(std::string key, std::string output = "", std::string dep = "");
    /// Stop the named timer, optionally synchronizing the communicator first.
    void Stop(std::string key, bool barrier = false);
    /// Stop every running timer.
    void StopAll();
    /// Return the elapsed time in seconds for the named entry.
    Real GetCurrentTime(std::string key);
    /// Print timing statistics for the given parent timer. The default gathers the full report.
    void ShowStats(int deps = -1);
};

extern Timer global_timer;

}  // namespace griddyn::paradae
