/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridSubModel.h"
#include <string>
namespace griddyn {
class Generator;

/// Discrete isochronous frequency controller that changes generator output in scheduled steps.
class IsocController: public GridSubModel {
  protected:
    model_parameter db = 0.005;  //!< Frequency-error deadband.
    model_parameter upStep = -0.01;  //!< Output increment used for the upward frequency correction.
    model_parameter downStep =
        0.02 * 0.25;  //!< Output increment used for the downward frequency correction.
    model_parameter upPeriod =
        1.0;  //!< Update interval for upward frequency corrections, in seconds.
    model_parameter downPeriod =
        0.25;  //!< Update interval for downward frequency corrections, in seconds.
    model_parameter maxLevel = 1.0;  //!< Upper bound on controller output.
    model_parameter minLevel = -1.0;  //!< Lower bound on controller output.
    model_parameter lastFreq = 0.0;  //!< Most recently sampled frequency.
    model_parameter integralTrigger =
        0.02;  //!< Integrated frequency error required to trigger an output adjustment.
    model_parameter integratorLevel =
        0.0;  //!< Accumulated frequency error used for adjustment decisions.
    Generator* gen = nullptr;  //!< Generator associated with this controller.

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct the controller with the supplied object name.
    explicit IsocController(const std::string& objName = "ISOC_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    virtual void updateA(CoreTime time) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    using GridSubModel::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    /** set the upper and lower limits usable for the IsocController
    @param[in] maxV  the upper limit on the value
    @param[in] minV  the lower limit on the value
    */
    virtual void setLimits(double minV, double maxV);
    /** set a new target level for the controller
    @param[in] newLevel the targeted level
    */
    virtual void setLevel(double newLevel);

    /// Record the latest frequency measurement.
    void setFreq(double freq);
    /// Reset the output and disable further scheduled updates.
    void deactivate();
    /// Schedule the next controller update relative to the supplied time.
    void activate(CoreTime time);
};

}  // namespace griddyn
