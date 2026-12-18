/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "griddyn/GridSubModel.h"
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
class SchedulerReg;
class Sensor;

/** Area generation control updated only at its configured sampling interval. */
class AGControl: public GridSubModel {
  protected:
    double ki = 0.005;  //!< Integral gain applied to the filtered area control error.
    double kp = 1.0;  //!< Proportional gain applied to the filtered area control error.
    double bias = -8.0;  //!< MW per 0.1 Hz, negative by convention
    double deadband = 0.0;  //!< MW of ACE
    double tf = 8.0;  //!< Area control error filter time constant, in seconds.
    double tr = 15.0;  //!< Regulation response time constant, in seconds.
    double ace = 0.0;  //!< MW, positive means excess export
    double filteredAce = 0.0;  //!< MW
    double integralAce = 0.0;  //!< MW seconds
    double requestedReg = 0.0;  //!< pu on system base
    double reg = 0.0;  //!< dispatched pu on system base
    double regUpAvailable = 0.0;  //!< Available upward regulation capacity.
    double regDownAvailable = 0.0;  //!< Available downward regulation capacity.
    double fixedFrequency = 1.0;  //!< pu; can be set by a Player
    double targetFrequency = 1.0;  //!< pu
    std::string
        frequencySensorName;  //!< Optional configured name of the frequency measurement source.
    Sensor* frequencySensor = nullptr;  //!< Resolved non-owning frequency sensor pointer.
    index_t frequencyOutput = 0;  //!< Selected output index of the frequency sensor.
    bool frequencyIsDeviation =
        false;  //!< Whether the selected measurement represents a deviation from nominal frequency.
    bool frequencyOutputExplicit =
        false;  //!< Whether a frequency output index was explicitly configured.
    bool frequencyDeviationExplicit =
        false;  //!< Whether frequency-deviation interpretation was explicitly configured.
    bool initialized = false;  //!< Whether AGC initialization is complete.
    std::vector<SchedulerReg*> schedList;  //!< Schedulers participating in area regulation.

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct area generation control with the supplied object name.
    explicit AGControl(const std::string& objName = "AGC_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    ~AGControl() override;

    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void updateA(CoreTime time) override;
    CoreTime updateB() override;

    double getOutput(const IOdata& inputs,
                     const StateData& sD,
                     const SolverMode& sMode,
                     index_t num = 0) const override;
    double getOutput(index_t num = 0) const override;
    void add(CoreObject* obj) override;
    /// Register a regulation scheduler with the area controller.
    void add(SchedulerReg* sched);
    void remove(CoreObject* obj) override;
    void set(std::string_view param, std::string_view val) override;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;

    /// Return the latest area control error in MW.
    double getACE() const { return ace; }
    /// Return the filtered area control error in MW.
    double getfACE() const { return filteredAce; }
    /// Return the current dispatched regulation power on system base.
    double getRegulation() const { return reg; }
    /// Recalculate the available regulation capacity and dispatch distribution.
    void regChange();

  private:
    void addInterchangeSlackParticipant();
    double measuredFrequency() const;
    double measuredACE() const;
    void dispatch();
};
}  // namespace griddyn
