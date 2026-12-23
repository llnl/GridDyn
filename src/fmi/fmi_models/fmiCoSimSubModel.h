/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "fmiSupport.h"
#include "griddyn/GridSubModel.h"
#include <map>
#include <memory>
#include <string>
#include <vector>

class Fmi2CoSimObject;
class OutputEstimator;

namespace griddyn::fmi {
/** @brief Dynamic submodel backed by an FMI 2.0 co-simulation FMU.
 * @ingroup gd_integrations
 */
class FmiCoSimSubModel: public GridSubModel {
  public:
    /// Flags controlling the FMI co-simulation submodel.
    enum FmiSubModelFlags {
        USE_OUTPUT_ESTIMATOR = OBJECT_FLAG2,
        FIXED_OUTPUT_INTERVAL = OBJECT_FLAG3,
        HAS_DERIVATIVE_FUNCTION = OBJECT_FLAG5,
    };

  protected:
    /// Wrapped FMI co-simulation instance.
    std::shared_ptr<Fmi2CoSimObject> cs;

    std::vector<OutputEstimator*> estimators;  //!< vector of objects used for output estimation
    /// Local co-simulation integration step.
    double localIntegrationTime = 0.01;

  private:
    int lastSeqID = 0;

  public:
    /// Construct the named co-simulation submodel with an optional FMI instance.
    FmiCoSimSubModel(const std::string& newName = "fmicosimsubmodel_#",
                     std::shared_ptr<Fmi2CoSimObject> fmi = nullptr);

    /// Construct a co-simulation submodel from an optional FMI instance.
    FmiCoSimSubModel(std::shared_ptr<Fmi2CoSimObject> fmi = nullptr);
    virtual ~FmiCoSimSubModel();
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    virtual void getParameterStrings(stringVec& pstr, ParamStringType pstype) const override;
    /// Return the names of mapped output variables.
    virtual stringVec getOutputNames() const;
    /// Return the names of mapped input variables.
    virtual stringVec getInputNames() const;
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    virtual void ioPartialDerivatives(const IOdata& inputs,
                                      const StateData& stateData,
                                      MatrixData<double>& matrixData,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;

    IOdata getOutputs(const IOdata& inputs,
                      const StateData& stateData,
                      const SolverMode& sMode) const override;
    virtual double getDoutdt(const IOdata& inputs,
                             const StateData& stateData,
                             const SolverMode& sMode,
                             index_t outputNum = 0) const override;
    virtual double getOutput(const IOdata& inputs,
                             const StateData& stateData,
                             const SolverMode& sMode,
                             index_t outputNum = 0) const override;

    virtual double getOutput(index_t outputNum = 0) const override;

    virtual void updateLocalCache([[maybe_unused]] const IOdata& inputs,
                                  [[maybe_unused]] const StateData& stateData,
                                  [[maybe_unused]] const SolverMode& sMode) override;
    /// Determine whether the FMU has been loaded.
    bool isLoaded() const;

  protected:
    /// Load the configured FMU.
    void loadFmu();

    /// Instantiate the configured FMU.
    void instantiateFMU();
    /// Prepare the FMU state for variable updates.
    void makeSettableState();
    /// Restore the saved FMU state.
    void resetState();
    /// Compute the partial derivative between the dependent and reference variables.
    double getPartial(int depIndex, int refIndex, RefMode mode);

    /// Load output Jacobian information, optionally for a selected output.
    void loadOutputJac(int index = -1);
};

}  // namespace griddyn::fmi
