/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// headers
#include "../gridOptObjects.h"
#include "griddyn/MatPowerCostCurve.h"
#include <string>
#include <vector>
// forward classes

namespace griddyn {
class GridLinkOpt;
class GridLoadOpt;
class GridGenOpt;
class GridBusOpt;
class Generator;

/// Optimization wrapper for generator power and production costs.
class GridGenOpt: public GridOptObject {
  public:
    const ModelDescription& getModelDescription() const override;
    using GridOptObject::set;
    /// Flags controlling generator optimization behavior.
    enum OptGenFlags {
        PIECEWISE_LINEAR_COST = 1,
    };

  protected:
    /// Underlying generator.
    Generator* gen = nullptr;
    /// Optimization bus to which the generator is connected.
    GridBusOpt* bus;
    /// Generator heat rate used to evaluate production cost.
    double m_heatRate = -kBigNum;
    /// Active power cost polynomial coefficients.
    std::vector<double> Pcoeff;
    /// Reactive power cost polynomial coefficients.
    std::vector<double> Qcoeff;
    /// Active power MATPOWER cost curve.
    MatPowerCostCurve activeCostCurve;
    /// Reactive power MATPOWER cost curve.
    MatPowerCostCurve reactiveCostCurve;
    /// Generator penalty cost.
    double m_penaltyCost = 0;
    /// Generator fuel cost.
    double m_fuelCost = -1;
    /// Generator power forecast.
    double m_forecast = -kBigNum;

  public:
    /// Construct an optimization object with the supplied object name.
    GridGenOpt(const std::string& objName = "");
    /// Construct the optimization wrapper for the supplied network object and name.
    GridGenOpt(CoreObject* obj, const std::string& objName = "");

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    CoreObject* sourceObject() const override;
    // add components

    virtual void add(CoreObject* obj) override;
    virtual void dynObjectInitializeA(std::uint32_t flags) override;
    virtual void loadSizes(const OptimizationMode& oMode) override;

    virtual void setValues(const OptimizationData& optimizationData,
                           const OptimizationMode& oMode) override;
    // for saving the state
    virtual void guessState(double time, double val[], const OptimizationMode& oMode) override;
    virtual void getTols(double tols[], const OptimizationMode& oMode) override;
    virtual void getVariableType(double sdata[], const OptimizationMode& oMode) override;

    virtual void valueBounds(double time,
                             double upperLimit[],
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
                          double deriv[],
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

    // parameter set functions
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    /** Store a MATPOWER/PYPOWER cost curve in the optimizer's per-unit variables.
        The source format expresses power in MW/MVAr; the adapter obtains the
        current system base from its attached Generator when converting it. */
    virtual void loadMatPowerCostCoeff(std::vector<double> coeff, int powerMode, int costModel);
    /// Load an active or reactive MATPOWER cost curve.
    void loadMatPowerCostCurve(const MatPowerCostCurve& curve, bool reactive = false);
    /** Whether this generator's active piecewise curve covers its current Pg bounds. */
    bool piecewiseCoversGenerationBounds(double time) const;
    /// Return the active or reactive MATPOWER cost curve.
    const MatPowerCostCurve& matPowerCostCurve(bool reactive = false) const
    {
        return reactive ? reactiveCostCurve : activeCostCurve;
    }
    // find components

    /** Attached physical generator; optimization data remains external to it. */
    Generator* sourceGenerator() const { return gen; }

    virtual GridOptObject* getBus(index_t index) const override;
    virtual GridOptObject* getArea(index_t index) const override;

  protected:
    /// Return the power base used for cost conversion.
    double powerBase() const;
    /// Convert a polynomial cost coefficient to the internal units for its order.
    double convertCostCoefficient(double value, units::unit unitType, int order) const;
    /// Check whether the active power cost is represented by a piecewise-linear curve.
    bool usesActivePiecewiseCost(const OptimizationMode& oMode) const;
    /// Check whether the active power cost curve is nonconvex.
    bool hasNonconvexActiveCost() const;
};

}  // namespace griddyn
