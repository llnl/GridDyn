/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../gridDynDefinitions.hpp"
#include <vector>

namespace griddyn {

class GridSecondary;
class DcBus;
class GridBus;
class Link;
class GridComponent;

/** @brief a set of  controls for a bus that manages controllable generators and loads for a dc bus
provides autogen functionality and manages controlled generators to help with the transition from
power flow to dynamic calculations also manages the direct connected buses and buses tied together
by perfect links
*/
class DcBusControls {
  public:
    DcBus* controlledBus;  //!< the bus that is being controlled

    double Pmin = -kBigNum;  //!< [pu]    real power maximum
    double Pmax = kBigNum;  //!< [pu]    real power maximum
    double autogenP = kBigNum;  //!< use an automatic generator to local match P load
    double autogenDelay = 0.0;  //!< time constant for automatic generation
    double autogenPact = 0;  //!< use an automatic generator to local match P load

    // for managing voltage control objects
    std::vector<GridSecondary*> controlObjects;  //!< object which control the voltage of the bus
    std::vector<Link*> proxyControlObject;  //!< object which act as an interface for remote objects
                                            //!< acting on a bus
    std::vector<Link*> controlLinks;  //!< set of Link which themselves act as controllable objects;
    std::vector<double>
        cfrac;  //!< the fraction of control power which should be allocated to a specific object

    std::vector<double> clinkFrac;  //!< the fraction of control power which should be allocated to
                                    //!< a specific controllable link

    // for coordinating node-breaker models and directly connected buses
    std::vector<DcBus*> slaveBusses;  //!< buses which are slaved to this bus
    GridBus* masterBus = nullptr;  //!< if the bus is a slave this is the master
    GridBus* directBus = nullptr;  //!< if the bus is direct connected this is the master

  public:
    /** @brief const*/
    explicit DcBusControls(DcBus* busToControl);
    /// Check whether DC bus active-power controls are available.
    bool hasAdjustments() const;
    /// Check whether the specified object participates in a DC bus adjustment.
    bool hasAdjustments(id_type_t sid) const;

    /// Return the available upward power adjustment at the specified time.
    double getAdjustableCapacityUp(CoreTime time) const;
    /// Return the available downward power adjustment at the specified time.
    double getAdjustableCapacityDown(CoreTime time) const;

    /// Register an object for power control, optionally recomputing participation.
    void addControlObject(GridComponent* comp, bool update);

    /// Remove an object from the control group and optionally update the controls.
    void removeControlObject(id_type_t oid, bool update);

    /** @brief  update the values used in voltage control*/
    void updateControls();
    /** @brief  update the values used in power control*/

    void mergeBus(DcBus* mbus);
    /// Remove the specified bus from the merged DC bus group.
    void unmergeBus(DcBus* mbus);
    /// Check the merged bus structure and update its connectivity.
    void checkMerge();
};

}  // namespace griddyn
