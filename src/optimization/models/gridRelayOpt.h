/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// headers
#include "../gridOptObjects.h"
#include <string>
// forward classes

namespace griddyn {
class GridLoadOpt;
class GridGenOpt;
class GridBusOpt;

class Relay;

/// Optimization wrapper for a network relay.
class GridRelayOpt: public GridOptObject {
  public:
    const ModelDescription& getModelDescription() const override;
    using GridOptObject::set;

  protected:
    /// Underlying simulation relay.
    Relay* relay = nullptr;

  public:
    /// Construct an optimization object with the supplied object name.
    GridRelayOpt(const std::string& objName = "");
    /// Construct the optimization wrapper for the supplied network object and name.
    GridRelayOpt(CoreObject* obj, const std::string& objName = "");
    ~GridRelayOpt();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    CoreObject* sourceObject() const override;
    // add components
    virtual void add(CoreObject* obj) override;

    // remove components
    virtual void remove(CoreObject* obj) override;

    /// Return the total number of optimization variables for the mode.
    virtual count_t objSize(const OptimizationMode& oMode);
    /// Return the number of continuous optimization variables.
    virtual count_t contObjSize(const OptimizationMode& oMode);
    /// Return the number of integer optimization variables.
    virtual count_t intObjSize(const OptimizationMode& oMode);
    /// Return the number of optimization constraints.
    virtual count_t constraintSize(const OptimizationMode& oMode);

    virtual void dynObjectInitializeA(std::uint32_t flags) override;

    virtual void setValues(const OptimizationData& of, const OptimizationMode& oMode) override;
    // for saving the state
    virtual void guessState(double time, double val[], const OptimizationMode& oMode) override;
    virtual void getTols(double tols[], const OptimizationMode& oMode) override;
    virtual void getVariableType(double sdata[], const OptimizationMode& oMode) override;

    virtual void valueBounds(double time,
                             double upLimit[],
                             double lowerLimit[],
                             const OptimizationMode& oMode) override;

    virtual void linearObj(const OptimizationData& of,
                           vectData<double>& linObj,
                           const OptimizationMode& oMode) override;
    virtual void quadraticObj(const OptimizationData& of,
                              vectData<double>& linObj,
                              vectData<double>& quadObj,
                              const OptimizationMode& oMode) override;

    virtual double objValue(const OptimizationData& of, const OptimizationMode& oMode) override;
    virtual void gradient(const OptimizationData& of,
                          double deriv[],
                          const OptimizationMode& oMode) override;
    virtual void jacobianElements(const OptimizationData& of,
                                  MatrixData<double>& md,
                                  const OptimizationMode& oMode) override;
    virtual void getConstraints(const OptimizationData& of,
                                MatrixData<double>& cons,
                                double upperLimit[],
                                double lowerLimit[],
                                const OptimizationMode& oMode) override;
    virtual void constraintValue(const OptimizationData& of,
                                 double cVals[],
                                 const OptimizationMode& oMode) override;
    virtual void constraintJacobianElements(const OptimizationData& of,
                                            MatrixData<double>& md,
                                            const OptimizationMode& oMode) override;
    virtual void getObjectiveNames(stringVec& objectiveNames,
                                   const OptimizationMode& oMode,
                                   const std::string& prefix = "") override;

    virtual void disable() override;
    // parameter set functions
    virtual void setOffsets(const OptimizationOffsets& newOffsets,
                            const OptimizationMode& oMode) override;

    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    // find components
    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;

  protected:
};

}  // namespace griddyn
