/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridSubModel.h"
#include <string>
#include <vector>

namespace griddyn {
class GridArea;
class Scheduler;

/// Base interface for dispatchers coordinating a collection of device schedulers.
class Dispatcher: public CoreObject {
  public:
    const ModelDescription& getModelDescription() const override;

  protected:
    double totalDispatch = 0.0;  //!< Total scheduled dispatch power.
    double capacity = 0.0;  //!< Aggregate dispatch capacity.
    double period = 0.0;  //!< Configured dispatch period.
    double dispatchTime = 0.0;  //!< Time associated with the most recent dispatch.
    unsigned int schedCount = 0;  //!< Number of registered schedulers.

    std::vector<Scheduler*> schedList;  //!< Schedulers coordinated by this dispatcher.

  public:
    /// Construct the dispatcher with the supplied model name.
    Dispatcher(const std::string& objName = "dispatcher_#");

    virtual ~Dispatcher();
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    /// Hook for transferring schedulers between dispatchers.
    void moveSchedulers(Dispatcher* dis);
    /// Establish the initial dispatch at the supplied simulation time.
    virtual double initialize(CoreTime time0, double dispatch);

    /// Update dispatch to satisfy a power request at the target time.
    virtual double updateP(CoreTime time, double required, double targetTime);
    /// Evaluate a dispatch request for the specified time.
    virtual double testP(CoreTime time, double required, double targetTime);
    /// Return the current total dispatch.
    double currentValue() { return totalDispatch; }

    virtual void add(CoreObject* obj) override;
    /// Register a scheduler with this dispatcher.
    virtual void add(Scheduler* sched);
    virtual void remove(CoreObject* obj) override;
    /// Remove the supplied scheduler from the dispatcher.
    virtual void remove(Scheduler* sched);

    using CoreObject::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    /// Hook for checking the available generation and dispatch capacity.
    virtual void checkGen();

  protected:
    /// Select the requested aggregate dispatch level.
    virtual void dispatch(double level);
};
}  // namespace griddyn
