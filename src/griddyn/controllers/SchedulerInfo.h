/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../gridDynDefinitions.hpp"

#define SCHEDULER_UPDATE 1501

namespace griddyn {
/// Pair of a scheduled time and its target power value.
class Tsched {
  public:
    CoreTime time = maxTime;  //!< Simulation time at which the target applies.
    double target = 0;  //!< Power target for the scheduled time.
    Tsched() {}
    /// Construct a time-value pair for a scheduled power target.
    Tsched(CoreTime atime, double atarget): time(atime), target(atarget) {}
};

// comparison operators for Tsched classes
bool operator<(const Tsched& td1, const Tsched& td2);

bool operator<=(const Tsched& td1, const Tsched& td2);

bool operator>(const Tsched& td1, const Tsched& td2);

bool operator>=(const Tsched& td1, const Tsched& td2);

bool operator==(const Tsched& td1, const Tsched& td2);

bool operator!=(const Tsched& td1, const Tsched& td2);

bool operator<(const Tsched& td1, CoreTime timeC);

bool operator<=(const Tsched& td1, CoreTime timeC);

bool operator>(const Tsched& td1, CoreTime timeC);

bool operator>=(const Tsched& td1, CoreTime timeC);

bool operator==(const Tsched& td1, CoreTime timeC);

bool operator!=(const Tsched& td1, CoreTime timeC);

}  // namespace griddyn
