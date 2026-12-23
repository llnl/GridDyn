/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "PulseSource.h"
#include <string>

namespace griddyn::sources {
/** A source generating a sinusoidal output
 */
class SineSource: public PulseSource {
  public:
    const ModelDescription& getModelDescription() const override;
    static const char pulsedFlag = OBJECT_FLAG4;  //!< indicator that the source should be pulsed
  protected:
    model_parameter frequency = 0.0;  //!<[Hz] frequency of an oscillation
    model_parameter phase = 0.0;  //!<[rad]  the offset angle
    CoreTime lastCycle = negTime;  //!< Time of the last completed sinusoidal cycle.
    model_parameter Amp = 0.0;  //!< the amplitude of the pulse
    CoreTime sinePeriod = maxTime;  //!< the period of the sinusoid
    model_parameter dfdt = 0.0;  //!< Rate of change of frequency (Hz/s).
    model_parameter dAdt = 0.0;  //!< [1/s] the rate of change of amplitude

  public:
    /// Construct the named signal source with the supplied initial output.
    SineSource(const std::string& objName = "sineSource_#", double startVal = 0.0);

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    using PulseSource::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void updateOutput(CoreTime time) override;
    virtual double computeOutput(CoreTime time) const override;
};
}  // namespace griddyn::sources
