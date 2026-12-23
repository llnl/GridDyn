/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../fmi_models/fmiMESubModel.h"
#include "fmiWrapper.hpp"
#include <string>
#include <vector>

namespace griddyn::fmi {
/// Adapt a Model Exchange FMU to a GridDyn component driven by GridDyn's solver.
/// @tparam BaseObj GridDyn component type that supplies the host interface.
template<class BaseObj>
class FmiMEWrapper: public FmiWrapper<FmiMESubModel, BaseObj> {
  public:
    /// Construct the host component with the given name.
    FmiMEWrapper(const std::string& objName): FmiWrapper<FmiMESubModel, BaseObj>(objName) {}
    /// Clone the component and its FMI submodel into a compatible destination.
    virtual CoreObject* clone(CoreObject* obj) const override
    {
        auto nobj = cloneBase<FmiMEWrapper, FmiWrapper<FmiMESubModel, BaseObj>>(this, obj);
        if (nobj == nullptr) {
            return obj;
        }

        return nobj;
    }

    /// Map the loaded FMU's signals and initialize the host for constant power flow.
    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            this->disable();
            return;
        }
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub->isLoaded()) {
            FmiWrapper<FmiMESubModel, BaseObj>::configureFmiIo();
            SET_CONTROLFLAG(flags, FORCE_CONSTANT_PFLOW_INITIALIZATION);
            BaseObj::pFlowObjectInitializeA(time0, flags);
        } else {
            this->disable();
        }
    }

    /// Set up the power-flow configuration if execution starts directly in dynamics.
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override
    {
        if (!BaseObj::opFlags[POWERFLOW_INITIALIZED]) {  // just to make sure we actually
            // initialized and didn't go directly to
            // the dynamic initialization
            pFlowObjectInitializeA(time0, flags);
        }
    }
    /// Delegate solver residual evaluation to the Model Exchange submodel.
    virtual void residual(const IOdata& inputs,
                          const StateData& sD,
                          double resid[],
                          const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->residual(inputs, sD, resid, sMode);
    }

    /// Evaluate continuous-state derivatives through the Model Exchange submodel.
    virtual void derivative(const IOdata& inputs,
                            const StateData& sD,
                            double deriv[],
                            const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->derivative(inputs, sD, deriv, sMode);
    }

    /// Add the FMU output sensitivities with respect to state variables.
    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& sD,
                                          MatrixData<double>& md,
                                          const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->outputPartialDerivatives(inputs, sD, md, sMode);
    }
    /// Add the FMU output sensitivities with respect to mapped component inputs.
    virtual void ioPartialDerivatives(const IOdata& inputs,
                                      const StateData& sD,
                                      MatrixData<double>& md,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->ioPartialDerivatives(
            inputs, sD, md, inputLocs, sMode);
    }
    /// Delegate assembly of the solver Jacobian to the Model Exchange submodel.
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& sD,
                                  MatrixData<double>& md,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->jacobianElements(
            inputs, sD, md, inputLocs, sMode);
    }

    /// Evaluate the Model Exchange event indicators in the solver's root array.
    virtual void rootTest(const IOdata& inputs,
                          const StateData& sD,
                          double roots[],
                          const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->rootTest(inputs, sD, roots, sMode);
    }
    /// Forward the roots found by the solver to the Model Exchange submodel.
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->rootTrigger(time, inputs, rootMask, sMode);
    }

    /// Synchronize the Model Exchange submodel with the solver time and state.
    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->setState(time, state, dstateDt, sMode);
    }

    /// Resolve an FMI field to its solver index or return the invalid location.
    virtual index_t findIndex(std::string_view field, const SolverMode& sMode) const override
    {
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return kInvalidLocation;
        }
        return FmiWrapper<FmiMESubModel, BaseObj>::fmisub->findIndex(field, sMode);
    }

    /// Update the host time and delegate the advance to the Model Exchange submodel.
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override
    {
        BaseObj::prevTime = time;
        if (FmiWrapper<FmiMESubModel, BaseObj>::fmisub == nullptr) {
            return;
        }
        FmiWrapper<FmiMESubModel, BaseObj>::fmisub->timestep(time, inputs, sMode);
    }
};
}  // namespace griddyn::fmi
