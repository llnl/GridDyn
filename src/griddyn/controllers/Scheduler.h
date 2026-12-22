/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Source.h"
#include "../comms/CommManager.h"
#include "SchedulerInfo.h"
#include <list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
class AGControl;
class Generator;
class Communicator;
class CommMessage;
class ReserveDispatcher;
/** object to manage scheduling for devices
 */
class Scheduler: public Source {
  public:
    const ModelDescription& getModelDescription() const override;

  protected:
    double pMax = kBigNum;  //!< [puMW] maximum set power
    double pMin = -kBigNum;  //!< [puMW] minimum set power
    double m_Base = 100;  //!< [MW] generator base power
    double pCurr = 0;  //!<[puMW] current power output
    std::list<Tsched> pTarget;  //!< target list
    std::shared_ptr<Communicator> commLink;  //!< communicator link
    comms::CommManager
        cManager;  //!< Communication configuration and message routing for schedule changes.
    std::uint64_t dispatcherId = 0;  //!< communication id of the dispatcher
  public:
    /// Construct a named scheduler with an initial power value.
    Scheduler(const std::string& objName = "scheduler_#", double initialValue = 0.0);
    /// Construct a scheduler with an initial power value and optional name.
    Scheduler(double initialValue, const std::string& objName = "scheduler_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual ~Scheduler();

    virtual void updateA(CoreTime time) override;
    /// Predict the scheduled power at the specified simulation time.
    virtual double predict(CoreTime time);

    /// Set a scheduled power target for the given simulation time.
    virtual void setTarget(CoreTime time, double target);
    /// Change the current power target.
    virtual void setTarget(double target);
    /// Read the target schedule from a time-series file.
    virtual void setTarget(const std::string& fileName);
    /// Load the supplied sequence of times and corresponding power targets.
    virtual void setTarget(std::vector<double>& time, std::vector<double>& target);
    /// Return the next scheduled power target.
    virtual double getTarget() const;
    /// Return the current scheduled base power.
    double getScheduledPower() const { return pCurr; }

  protected:
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

  public:
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    virtual void setFlag(std::string_view flag, bool val = true) override;
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
    /** tie the scheduler to a dispatcher */
    virtual void dispatcherLink();
    /** get the maximum available power within a specified time window
    @param[in] time the time window to make the power
    */
    virtual double getMax(CoreTime time = maxTime) const;
    /** get the low power level available within a specified time window
    @param[in] time the time window to make the power level
    */
    virtual double getMin(CoreTime time = maxTime) const;

  protected:
    /// Insert or replace a time-value target in the target sequence.
    virtual void insertTarget(Tsched targetSchedule);
    /// Clear queued schedule targets.
    void clearSchedule();
    /// Process a communication message addressed to this scheduler.
    virtual void receiveMessage(std::uint64_t sourceID,
                                const std::shared_ptr<CommMessage>& message);
};

/** @brief scheduler that can deal with ramping of the power on a continuous basis
as well as handling spinning reserve like capacity in an object
*/
class SchedulerRamp: public Scheduler {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Strategies for positioning the power ramp relative to scheduled target times.
    enum RampMode {
        MID_POINT,  //!< Start the configured ramp window centered on the target time.
        JUST_IN_TIME,  //!< Start at the latest feasible time to reach the target.
        ON_TARGET_RAMP,  //!< Begin the ramp at the target time and finish afterward.
        DELAYED,  //!< Delay the ramp according to the configured ramp window.
        INTERP,  //!< Ramp toward the target over the interval from the previous target.
    };

  protected:
    double rampUp = kBigNum;  //!< maximum ramp rate in the up direction
    double rampDown = kBigNum;  //!< maximum ramp rate in the down direction
    CoreTime rampTime = 20.0 * 60.0;  //!< the ramp window
    double dpdt = 0.0;  //!< the actual ramp rate
    double pRampCurr = 0.0;  //!< the current scheduled ramp rate
    CoreTime lastTargetTime = negTime;  //!< the time of the last scheduled target power level

    double ramp10Up = kBigNum;  //!< [puMW] Maximum upward change over 10 minutes
    double ramp30Up = kBigNum;  //!< [puMW] Maximum upward change over 30 minutes
    double ramp10Down = kBigNum;  //!< [puMW] Maximum downward change over 10 minutes
    double ramp30Down = kBigNum;  //!< [puMW] Maximum downward change over 30 minutes
    RampMode mode = INTERP;  //!< the interpolation mode
    bool rampCompletionPending =
        false;  //!< Whether an unfinished ramp requires a future completion event.
    CoreTime rampCompletionTime =
        maxTime;  //!< Scheduled time of the current ramp completion event.

    // spinning reserve capacity
    double reserveAvail = 0.0;  //!< the amount of reserve power in the generator
    double reserveUse = 0.0;  //!< the amount of reserve power to use
    CoreTime reserveRampTime = 15.0 * 60.0;  //!< the time window the object has to meet the reserve
    double reserveAct = 0.0;  //!< the actual current reserve
    double reservePriority = 0.0;  //!< the priority level of the reserve

  private:
    friend class ReserveDispatcher;
    ReserveDispatcher* reserveDispatcher = nullptr;
    void reserveDispatcherLink();

  public:
    /// Construct a scheduler that supports continuous ramps and reserve.
    explicit SchedulerRamp(const std::string& objName = "schedulerRamp_#");
    /// Construct a ramp scheduler with the supplied initial power.
    SchedulerRamp(double initialValue, const std::string& objName = "schedulerRamp_#");
    ~SchedulerRamp() override;

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    using Scheduler::setTarget;
    /// Schedule a target time and power while respecting the configured ramp policy.
    void setTarget(CoreTime time, double target) override;
    /// Set the target power for the ramp scheduler.
    void setTarget(double target) override;
    /// Read time-value targets for ramped dispatch from a file.
    void setTarget(const std::string& fileName) override;

    virtual void updateA(CoreTime time) override;
    /// Predict power at the requested time, considering the current ramp and reserve.
    virtual double predict(CoreTime time) override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    /// Return the time until the next relevant ramp transition.
    virtual double getRampTime() const;
    /// Return the current effective ramp rate.
    virtual double getRamp() const;
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    /// Request a reserve power target to be reached using the configured limits.
    virtual void setReserveTarget(double target);
    /// Return the requested reserve target.
    double getReserveTarget() { return reserveUse; }
    /// Return the reserve power currently delivered.
    double getReserveUse() { return reserveAct; }
    /// Return the configured available reserve capacity.
    double getReserveAvailable() { return reserveAvail; }
    virtual void dispatcherLink() override;
    virtual double getMax(CoreTime time = maxTime) const override;
    virtual double getMin(CoreTime time = maxTime) const override;

  protected:
    /// Return the effective maximum upward ramp rate, accounting for reserved capacity.
    double getRampLimitUp() const;
    /// Return the effective maximum downward ramp rate.
    double getRampLimitDown() const;
    /// Update the power target and ramp parameters for the current schedule.
    virtual void updatePTarget();
    /// Insert a target into the ramp scheduler's ordered sequence.
    virtual void insertTarget(Tsched targetSchedule) override;

    /// Handle scheduling and reserve messages received from another component.
    virtual void receiveMessage(std::uint64_t sourceID,
                                const std::shared_ptr<CommMessage>& message) override;
};

/** @brief scheduler targeted at handling regulation management
 */
class SchedulerReg: public SchedulerRamp {
  protected:
    double regMax;  //!< the maximum regulation an object has
    double regMin;  //!< the minimum regulation level

    double regRampUp;  //!< the rate at which the regulation must ramp
    double regRampDown;  //!< the maximum rate at which regulation can ramp down
    double regCurrent = 0;  //!< the current regulation output
    double regTarget = 0.0;  //!< the current regulation target
    double regUpFrac = 0.0;  //!< the capacity of the object to keep for regulation up purposes
    double regDownFrac = 0.0;  //!< the capacity of the object to keep for regulation down purposes
    /// Priority assigned for regulation participation.
    double regPriority = 0.0;  // a priority queue for the AGC controller if used.
    bool regEnabled = false;  //!< flag indicating that the regulation system is active
    double participationRating = 0.0;  //!< regulation participation rating base
    bool baseUpdateInProgress = false;  //!< separate schedule and regulation ramps
  private:
    friend class AGControl;
    AGControl* agcController = nullptr;
    void updateRegulationLimits();
    void validateRegulationBounds(double baseMW,
                                  double minValue,
                                  double maxValue,
                                  double upFraction,
                                  double downFraction,
                                  bool regulationEnabled) const;

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a scheduler with regulation support.
    explicit SchedulerReg(const std::string& objName = "schedulerReg_#");
    /// Construct a regulation scheduler with an initial base power.
    SchedulerReg(double initialValue, const std::string& objName = "schedulerReg_#");
    /// Construct a regulation scheduler with initial base power and regulation output.
    SchedulerReg(double initialValue,
                 double initialReg,
                 const std::string& objName = "schedulerReg_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    ~SchedulerReg();
    /// Set the requested regulation power.
    void setReg(double regLevel);

    /// Return the requested regulation target.
    double getRegTarget() const { return regTarget; }
    /// Return currently delivered regulation power.
    double getReg() const { return regCurrent; }
    /// Return the upward regulation capacity on the configured participation rating.
    double getRegUpAvailable() const { return regUpFrac * participationRating; }
    /// Return the downward regulation capacity on the configured participation rating.
    double getRegDownAvailable() const { return regDownFrac * participationRating; }
    /// Report whether regulation is enabled for this scheduler.
    bool getRegEnabled() const { return regEnabled; }

    void updateA(CoreTime time) override;
    /// Predict total power including scheduled and regulation ramp contributions.
    double predict(CoreTime time) override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    /// Return the effective ramp rate including regulation.
    double getRamp() const override;
    /// Return the time until the next base or regulation ramp transition.
    double getRampTime() const override;

    /// Configure regulation enablement and optional upward and downward capacity fractions.
    void regSettings(bool active, double upFrac = -1.0, double downFrac = -1.0);

    using SchedulerRamp::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
    virtual void dispatcherLink() override;
    virtual double getMax(CoreTime time = maxTime) const override;
    virtual double getMin(CoreTime time = maxTime) const override;

  protected:
    /// Handle scheduler messages including regulation requests.
    virtual void receiveMessage(std::uint64_t sourceID,
                                const std::shared_ptr<CommMessage>& message) override;
};

}  // namespace griddyn
