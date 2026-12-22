/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridSubModel.h"
#include "gmlc/utilities/vectorOps.hpp"
#include <string>
#include <vector>

namespace griddyn {
class GridArea;
class SchedulerRamp;

/** in development object to manage the dispatch of reserve generation
 */
class ReserveDispatcher: public CoreObject {
  public:
    const ModelDescription& getModelDescription() const override;

  protected:
    double thresholdStart = kBigNum;  //!< Power shortfall at which reserve dispatch can start.
    double thresholdStop = kBigNum;  //!< Threshold at which dispatch can be released.
    double currentDispatch = 0.0;  //!< Total reserve power currently dispatched.
    double reserveAvailable = 0.0;  //!< Total currently available reserve capacity.
    CoreTime dispatchTime = negTime;  //!< Time of the last dispatch change.
    CoreTime dispatchInterval =
        60.0 * 5.0;  //!< Minimum interval between dispatch adjustments, in seconds.

    count_t schedCount = 0;  //!< Number of reserve-capable schedulers.
    std::vector<SchedulerRamp*> schedList;  //!< Schedulers providing reserve capacity.
    std::vector<double>
        reserveAvailableByScheduler;  //!< Available reserve capacity indexed by scheduler.
    std::vector<double> reserveUsed;  //!< Dispatched reserve power indexed by scheduler.

  public:
    /// Construct a reserve dispatcher with the supplied object name.
    explicit ReserveDispatcher(const std::string& objName = "reserveDispatch_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual ~ReserveDispatcher();

    /// Initialize reserve dispatch at the specified simulation time.
    virtual double dynInitializeA(CoreTime time0, double dispatchSet);

    /// Move reserve-capable schedulers from the supplied dispatcher into this one.
    void moveSchedulers(ReserveDispatcher* dispatcherToMove);

    /// Update reserve dispatch in response to a shortfall and the configured thresholds.
    virtual double updateP(CoreTime time, double pShort);
    /// Evaluate the shortfall against the dispatch thresholds, permitting new dispatch when
    /// eligible.
    virtual double testP(CoreTime time, double pShort);
    /// Return the currently dispatched reserve power.
    double getOutput(index_t /*num*/ = 0) { return currentDispatch; }

    /// Register a ramp scheduler as a source of reserve.
    virtual void add(SchedulerRamp* sched);
    virtual void add(CoreObject* obj) override;

    /// Remove a ramp scheduler from the reserve dispatch group.
    virtual void remove(SchedulerRamp* sched);
    virtual void remove(CoreObject* obj) override;

    using CoreObject::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    /// Return the total reserve capacity still available for dispatch.
    double getAvailable() const
    {
        return (reserveAvailable > currentDispatch) ? reserveAvailable - currentDispatch : 0.0;
    }

    /// Recompute dispatch capacity after a scheduler change.
    virtual void schedChange();

  protected:
    /// Refresh the reserve availability and usage of the participating schedulers.
    virtual void checkGen();
    /// Distribute the requested reserve level among the managed schedulers.
    virtual void dispatch(double level);
};
}  // namespace griddyn
