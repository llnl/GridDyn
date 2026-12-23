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

class Link;

/// Optimization wrapper for a transmission link.
class GridLinkOpt: public GridOptObject {
  public:
    const ModelDescription& getModelDescription() const override;
    using GridOptObject::set;
    /// Flags controlling the link optimization representation.
    enum BusFlags {

    };

  protected:
    /// Optimization object for the first terminal bus.
    GridBusOpt* B1;
    /// Optimization object for the second terminal bus.
    GridBusOpt* B2;

    /// Underlying transmission link.
    Link* link = nullptr;
    /// Maximum upward ramp rate.
    double rampUpLimit;
    /// Maximum downward ramp rate.
    double rampDownLimit;

  public:
    /// Construct an optimization object with the supplied object name.
    GridLinkOpt(const std::string& objName = "");
    /// Construct the optimization wrapper for the supplied network object and name.
    GridLinkOpt(CoreObject* obj, const std::string& objName = "");
    ~GridLinkOpt();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    CoreObject* sourceObject() const override;
    // add components
    virtual void add(CoreObject* obj) override;

    // remove components
    virtual void remove(CoreObject* obj) override;

    virtual void dynObjectInitializeA(std::uint32_t flags) override;
    virtual void loadSizes(const OptimizationMode& oMode) override;

    virtual void setValues(const OptimizationData& optimizationData,
                           const OptimizationMode& oMode) override;
    // for saving the state
    virtual void guessState(double time, double val[], const OptimizationMode& oMode) override;
    virtual void getTols(double tols[], const OptimizationMode& oMode) override;
    virtual void getVariableType(double sdata[], const OptimizationMode& oMode) override;

    virtual void valueBounds(double time,
                             double upLimit[],
                             double lowerLimit[],
                             const OptimizationMode& oMode) override;

    virtual void linearObj(const OptimizationData& optimizationData,
                           vectData<double>& linObj,
                           const OptimizationMode& oMode) override;
    virtual void quadraticObj(const OptimizationData& optimizationData,
                              vectData<double>& linObj,
                              vectData<double>& quadObj,
                              const OptimizationMode& oMode) override;

    virtual double objValue(const OptimizationData& optimizationData,
                            const OptimizationMode& oMode) override;
    virtual void gradient(const OptimizationData& optimizationData,
                          double grad[],
                          const OptimizationMode& oMode) override;
    virtual void jacobianElements(const OptimizationData& optimizationData,
                                  MatrixData<double>& matrixDataRef,
                                  const OptimizationMode& oMode) override;
    virtual void getConstraints(const OptimizationData& optimizationData,
                                MatrixData<double>& cons,
                                double upperLimit[],
                                double lowerLimit[],
                                const OptimizationMode& oMode) override;
    virtual void constraintValue(const OptimizationData& optimizationData,
                                 double cVals[],
                                 const OptimizationMode& oMode) override;
    virtual void constraintJacobianElements(const OptimizationData& optimizationData,
                                            MatrixData<double>& matrixDataRef,
                                            const OptimizationMode& oMode) override;
    virtual void getObjectiveNames(stringVec& objectiveNames,
                                   const OptimizationMode& oMode,
                                   const std::string& prefix = "") override;

    virtual void disable() override;

    virtual void setOffsets(const OptimizationOffsets& newOffsets,
                            const OptimizationMode& oMode) override;

    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    // find components
    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;

    virtual GridOptObject* getBus(index_t index) const override;
    virtual GridOptObject* getArea(index_t index) const override;

    /** Signed DC active-power flow leaving the specified bus. */
    double dcPowerFlow(const GridBusOpt* sourceBus,
                       const OptimizationData& optimizationData,
                       const OptimizationMode& oMode) const;
    /** Add derivatives of signed DC flow to a bus-balance row. */
    void dcPowerFlowJacobian(const GridBusOpt* sourceBus,
                             index_t constraintRow,
                             MatrixData<double>& matrixDataRef,
                             const OptimizationMode& oMode) const;

    /** Return true when the physical link can participate in a DC model. */
    bool isDcFlowValid() const;
    /** Return true when an active finite thermal limit creates a DC row. */
    bool hasDcFlowLimit() const;
    /** Return true when an active meaningful angle-difference limit creates a DC row. */
    bool hasDcAngleLimit() const;

  protected:
    /// Check whether the link participates in the DC optimization model.
    bool isActiveDcLink() const;
    /// Return the coefficient relating DC link flow to the bus angle difference.
    double dcFlowCoefficient() const;
    /// Return the phase shift used by the DC flow model.
    double dcPhaseShift() const;
};

}  // namespace griddyn
