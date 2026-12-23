/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GridSubModel.h"
#include "submodels/controlBlocks/ControlBlock.h"
#include "submodels/controlBlocks/DeadbandBlock.h"
#include "submodels/controlBlocks/DelayBlock.h"
#include <string>

namespace griddyn {
inline constexpr int govOmegaInLocation = 0;
inline constexpr int govpSetInLocation = 1;
inline constexpr int govElectricalPowerInLocation = 2;
/** @brief class defining the interface for a governor
 the governor class is a really basic governor it includes two time constants
and takes as input the frequency and power setting*/
class Governor: public GridSubModel {
  public:
    /** @brief flags for governor control*/
    enum GovernorFlags {
        IGNORE_DEADBAND = OBJECT_FLAG2,  //!< indicator that the deadband block should be ignored
        IGNORE_FILTER = OBJECT_FLAG3,  //!< indicator that the filter block should be ignored
        IGNORE_THROTTLE = OBJECT_FLAG4,  //!< indicator that the delay block should be ignored
        P_LIMITED = OBJECT_FLAG5,  //!< indicator that power level was limited
        P_LIMIT_HIGH = OBJECT_FLAG6,  //!< indicator that the throttle level was at the high limit
        USES_PLIMITS = OBJECT_FLAG7,  //!< indicator that the governor uses limits
        USES_RAMPLIMITS = OBJECT_FLAG8,  //!< indicator that the governor had ramp limits
    };

  protected:
    double K = 16.667;  //!< [pu] droop gain (1/R)
    double T1 = 0.1;  //!< [s]   droop control time constant 1
    double T2 = 0.0;  //!< [s]   droop control  time constant 2
    double T3 = 0.0;  //!< [s]  throttle response
    double Pmax = kBigNum;  //!< [pu] maximum turbine output
    double Pmin = -kBigNum;  //!< [pu] minimum turbine output
    double Pset = 0.0;  //!< [pu] Set point and initial Pm
    double Wref = -kBigNum;  //!<[rad]  reference frequency
    double deadbandHigh = -kBigNum;  //!< upper threshold on the deadband;
    double deadbandLow = kBigNum;  //!< lower threshold on the deadband;
    double machineBasePower = 100.0;  //!< the machine base of the generator;
    blocks::DeadbandBlock dbb;  //!< block managing the deadband
    blocks::ControlBlock cb;  //!< block managing the filtering functions on the frequency response
    blocks::DelayBlock delay;  //!< block managing the throttle filter
  public:
    /** @brief constructor*/
    explicit Governor(const std::string& objName = "gov_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    /** @brief destructor*/
    virtual ~Governor();
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    virtual void set(std::string_view param, std::string_view val) override;
    /// Set a numeric governor parameter, converting the supplied units as required.
    virtual void set(std::string_view param,
                     double val,
                     gridUnits::units_t unitType = gridUnits::defUnit) override;
    virtual void setFlag(std::string_view flag, bool val) override;
    /// Return a numeric governor parameter in the requested units.
    virtual double get(std::string_view param,
                       gridUnits::units_t unitType = gridUnits::defUnit) const override;
    virtual index_t findIndex(std::string_view field, const SolverMode& sMode) const override;
    virtual void residual(const IOdata& inputs,
                          const StateData& sD,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& sD,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& sD,
                                  MatrixData<double>& md,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& sD,
                          double roots[],
                          const SolverMode& sMode) override;

  protected:
    // virtual void setTime(CoreTime time){prevTime=time;};
};

}  // namespace griddyn
