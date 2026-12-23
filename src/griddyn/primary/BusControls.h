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
class AcBus;
class GridBus;
class Link;
class GridComponent;

/** @brief a set of  controls for a bus that manages controllable generators and loads
 provides autogen functionality and manages controlled generators to help with the transition from
power flow to dynamic calculations also manages the direct connected buses and buses tied together
by perfect links
*/
class BusControls {
  public:
    AcBus* controlledBus;  //!< the bus that is being controlled

    double Qmin = -kBigNum;  //!< [pu]    reactive power minimum
    double Qmax = kBigNum;  //!< [pu]    reactive power maximum
    double Pmin = -kBigNum;  //!< [pu]    real power maximum
    double Pmax = kBigNum;  //!< [pu]    real power maximum
    double autogenP = kBigNum;  //!< use an automatic generator to local match P load
    double autogenQ = kBigNum;  //!< use an automatic generator to locally match Q load
    double autogenDelay = 0.0;  //!< time constant for automatic generation
    double autogenPact = 0;  //!< use an automatic generator to local match P load
    double autogenQact = 0;  //!< use an automatic generator to locally match Q load

    // for managing voltage control objects
    std::vector<GridSecondary*> vControlObjects;  //!< object which control the voltage of the bus
    std::vector<Link*> proxyVControlObject;  //!< object which act as an interface for remote
                                             //!< objects acting on a bus
    std::vector<Link*>
        vControlLinks;  //!< set of Link which themselves act as controllable objects;
    std::vector<double>
        vcfrac;  //!< the fraction of control power which should be allocated to a specific object
    std::vector<double> vcfracInput;  //!< the original voltage-control weights before normalization

    std::vector<double> vclinkFrac;  //!< the fraction of control power which should be allocated to
                                     //!< a specific controllable link
    std::vector<double>
        vclinkFracInput;  //!< the original link-control weights before normalization

    // for managing p control objects
    std::vector<GridSecondary*> pControlObjects;  //!< object which control the angle of a bus
    std::vector<Link*> proxyPControlObject;  //!< object which act as an interface for remote
                                             //!< objects acting on a bus
    std::vector<Link*>
        pControlLinks;  //!< set of Link which themselves act as controllable power objects;
    std::vector<double>
        pcfrac;  //!< the fraction of control power which should be allocated to a specific object
    std::vector<double> pclinkFrac;  //!< the fraction of control power which should be allocated to
                                     //!< a specific controllable link

    // for coordinating node-breaker models and directly connected buses
    std::vector<AcBus*> slaveBusses;  //!< buses which are slaved to this bus
    GridBus* masterBus = nullptr;  //!< if the bus is a slave this is the master
    GridBus* directBus = nullptr;  //!< if the bus is direct connected this is the master

  public:
    /** @brief const*/
    explicit BusControls(AcBus* busToControl);

    /// Check whether the object identified by sid participates in voltage adjustment.
    bool hasVoltageAdjustments(id_type_t sid) const;
    /// Check whether the object identified by sid participates in active-power adjustment.
    bool hasPowerAdjustments(id_type_t sid) const;

    /// Return the available upward active-power adjustment at the requested time.
    double getAdjustableCapacityUp(CoreTime time) const;
    /// Return the available downward active-power adjustment at the requested time.
    double getAdjustableCapacityDown(CoreTime time) const;

    /// Register a component for active-power control and optionally update the distribution.
    void addPowerControlObject(GridComponent* comp, bool update);
    /// Register a component for voltage control and optionally update the distribution.
    void addVoltageControlObject(GridComponent* comp, bool update);

    /// Remove the identified component from active-power control, optionally updating the controls.
    void removePowerControlObject(id_type_t oid, bool update);
    /// Remove the identified component from voltage control, optionally updating the controls.
    void removeVoltageControlObject(id_type_t oid, bool update);

    /** @brief  update the values used in voltage control*/
    void updateVoltageControls();
    /** @brief  update the values used in power control*/
    void updatePowerControls();
    /** @brief update aggregate limits without changing controller topology. */
    void updateVoltageControlLimits();
    /// Recalculate limits and participation data for the active-power control group.
    void updatePowerControlLimits();

    /// Check whether the active-power and voltage control groups contain the same objects.
    bool checkIdenticalControls();

    /// Combine the control relationships with those of another electrically merged AC bus.
    void mergeBus(AcBus* mbus);
    /// Remove the specified AC bus from the merged group.
    void unmergeBus(AcBus* mbus);
    /// Check and maintain the connectivity of the merged bus group.
    void checkMerge() const;
};

}  // namespace griddyn
