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
class GridBusOpt;
class ZipLoad;

/// Optimization wrapper for a ZIP load.
class GridLoadOpt: public GridOptObject {
  public:
    const ModelDescription& getModelDescription() const override;

  protected:
    /// Optimization bus to which the load is connected.
    GridBusOpt* bus = nullptr;
    /// Underlying ZIP load.
    ZipLoad* load = nullptr;

  public:
    /// Construct an optimization object with the supplied object name.
    GridLoadOpt(const std::string& objName = "");
    /// Construct the optimization wrapper for the supplied network object and name.
    GridLoadOpt(CoreObject* obj, const std::string& objName = "");

    ~GridLoadOpt();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    CoreObject* sourceObject() const override;

    virtual void add(CoreObject* obj) override;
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

    virtual GridOptObject* getBus(index_t index) const override;
    virtual GridOptObject* getArea(index_t index) const override;

  protected:
};

}  // namespace griddyn
