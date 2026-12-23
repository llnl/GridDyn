/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../fmi_models/fmiCoSimSubModel.h"
#include "fmiWrapper.hpp"
#include <string>
#include <vector>

namespace griddyn::fmi {
/// Adapt a Co-Simulation FMU to a GridDyn component that exchanges signals at time steps.
/// @tparam BaseObj GridDyn component type that supplies the host interface.
template<class BaseObj>
class FmiCoSimWrapper: public FmiWrapper<FmiCoSimSubModel, BaseObj> {
  public:
    /// Construct the host component with the given name.
    FmiCoSimWrapper(const std::string& objName): FmiWrapper<FmiCoSimSubModel, BaseObj>(objName) {}
    /// Clone the component and its FMI submodel into a compatible destination.
    CoreObject* clone(CoreObject* obj) const override
    {
        auto nobj = cloneBase<FmiCoSimWrapper, FmiWrapper<FmiCoSimSubModel, BaseObj>>(this, obj);
        if (nobj == nullptr) {
            return obj;
        }
        return nobj;
    }

    /// Map the loaded FMU's signals and initialize the host for constant power flow.
    void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override
    {
        if (FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->isLoaded()) {
            FmiWrapper<FmiCoSimSubModel, BaseObj>::configureFmiIo();
            SET_CONTROLFLAG(flags, FORCE_CONSTANT_PFLOW_INITIALIZATION);

            BaseObj::pFlowObjectInitializeA(time0, flags);

        } else {
            this->disable();
        }
    }

    /// Forward the residual callback to the Co-Simulation submodel.
    void residual(const IOdata& inputs,
                  const StateData& sD,
                  double resid[],
                  const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->residual(inputs, sD, resid, sMode);
    }

    /// Forward the derivative callback to the Co-Simulation submodel.
    void derivative(const IOdata& inputs,
                    const StateData& sD,
                    double deriv[],
                    const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->derivative(inputs, sD, deriv, sMode);
    }

    /// Ask the Co-Simulation submodel to add output sensitivities to the matrix.
    void outputPartialDerivatives(const IOdata& inputs,
                                  const StateData& sD,
                                  MatrixData<double>& md,
                                  const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->outputPartialDerivatives(inputs,
                                                                                sD,
                                                                                md,
                                                                                sMode);
    }
    /// Ask the Co-Simulation submodel to add sensitivities to mapped inputs.
    void ioPartialDerivatives(const IOdata& inputs,
                              const StateData& sD,
                              MatrixData<double>& md,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->ioPartialDerivatives(
            inputs, sD, md, inputLocs, sMode);
    }
    /// Delegate Jacobian contributions to the Co-Simulation submodel.
    void jacobianElements(const IOdata& inputs,
                          const StateData& sD,
                          MatrixData<double>& md,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->jacobianElements(
            inputs, sD, md, inputLocs, sMode);
    }

    /// Forward root evaluation to the Co-Simulation submodel.
    void rootTest(const IOdata& inputs,
                  const StateData& sD,
                  double roots[],
                  const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->rootTest(inputs, sD, roots, sMode);
    }
    /// Forward the roots detected by the solver to the Co-Simulation submodel.
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->rootTrigger(time, inputs, rootMask, sMode);
    }

    /// Forward the solver time and state data to the Co-Simulation submodel.
    void setState(CoreTime time,
                  const double state[],
                  const double dstateDt[],
                  const SolverMode& sMode) override
    {
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->setState(time, state, dstateDt, sMode);
    }

    /// Resolve a named field through the Co-Simulation submodel.
    index_t findIndex(std::string_view field, const SolverMode& sMode) const override
    {
        return FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->findIndex(field, sMode);
    }

    /// Update the host time and ask the submodel to advance with the supplied inputs.
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override
    {
        BaseObj::prevTime = time;
        FmiWrapper<FmiCoSimSubModel, BaseObj>::fmisub->timestep(time, inputs, sMode);
    }
};
}  // namespace griddyn::fmi
