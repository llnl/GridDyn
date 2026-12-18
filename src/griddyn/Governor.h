/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GridSubModel.h"
#include "blocks/ControlBlock.h"
#include "blocks/DeadbandBlock.h"
#include "blocks/DelayBlock.h"
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
inline constexpr int govOmegaInLocation = 0;  //!< Input slot for machine speed.
inline constexpr int govpSetInLocation = 1;  //!< Input slot for the mechanical power reference.
inline constexpr int govElectricalPowerInLocation =
    2;  //!< Input slot for the electrical power feedback.
/** @brief Base interface and basic implementation for turbine governor models.
 *
 * The basic governor accepts frequency and mechanical power reference signals and uses two time
 * constants.
 * @ingroup gd_dynamics
 */
class Governor: public GridSubModel {
  public:
    /** @brief flags for governor control*/
    enum GovernorFlags {
        IGNORE_DEADBAND = OBJECT_FLAG2,  //!< indicator that the deadband block should be ignored
        IGNORE_FILTER = OBJECT_FLAG3,  //!< indicator that the filter block should be ignored
        IGNORE_THROTTLE = OBJECT_FLAG4,  //!< indicator that the delay block should be ignored
        POWER_LIMITED = OBJECT_FLAG5,  //!< indicator that power level was limited
        POWER_LIMIT_HIGH =
            OBJECT_FLAG6,  //!< indicator that the throttle level was at the high limit
        USES_POWER_LIMITS = OBJECT_FLAG7,  //!< indicator that the governor uses limits
        USES_RAMP_LIMITS = OBJECT_FLAG8,  //!< indicator that the governor had ramp limits
    };

  protected:
    model_parameter K = 16.667;  //!< [pu] droop gain (1/R)
    model_parameter T1 = 0.1;  //!< [s]   droop control time constant 1
    model_parameter T2 = 0.0;  //!< [s]   droop control  time constant 2
    model_parameter T3 = 0.0;  //!< [s]  throttle response
    model_parameter Pmax = kBigNum;  //!< [pu] upper governor limit
    model_parameter Pmin = -kBigNum;  //!< [pu] lower governor limit
    model_parameter Pset = 0.0;  //!< [pu] Set point and initial Pm
    model_parameter Wref = -kBigNum;  //!<[rad]  reference frequency
    model_parameter deadbandHigh = -kBigNum;  //!< upper threshold on the deadband;
    model_parameter deadbandLow = kBigNum;  //!< lower threshold on the deadband;
    model_parameter machineBasePower = 100.0;  //!< the machine base of the generator;
    bool strictInitialLimitChecking = false;  //!< reject initial outputs above upper limits
    double initialSetpointOverdrive = 0.0;  //!< reference offset for an initially active limit
    blocks::DeadbandBlock dbb;  //!< block managing the deadband
    blocks::ControlBlock cb;  //!< block managing the filtering functions on the frequency response
    blocks::DelayBlock delay;  //!< block managing the throttle filter
  public:
    /** @brief constructor*/
    explicit Governor(const std::string& objName = "gov_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    /** @brief destructor*/
    virtual ~Governor();
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

  protected:
    /** Configure the initial governor-limit policy from simulation flags. */
    void setInitialLimitPolicy(std::uint32_t flags);

    /**
     * Check an initialized value against the governor upper limit.
     *
     * The default policy raises Pmax to an exceeded initialized value and emits
     * a warning. Strict initialization returns false so the caller can retain
     * its model-specific initialization error.
     */
    bool adjustInitialUpperLimit(double initialValue, std::string_view limitName);
    /// Return the supplied power reference including any initialization overdrive.
    double effectivePowerSetpoint(const IOdata& inputs) const;
    /** Resolve legacy valve-limit names for models that use the shared governor limits. */
    static std::string_view canonicalValveLimitName(std::string_view param);

  public:
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    virtual void setFlag(std::string_view flag, bool val) override;
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    virtual void residual(const IOdata& inputs,
                          const StateData& stateData,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateData,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateData,
                          double roots[],
                          const SolverMode& sMode) override;

    virtual const std::vector<stringVec>& inputNames() const override;
    virtual const std::vector<stringVec>& outputNames() const override;
};

}  // namespace griddyn
