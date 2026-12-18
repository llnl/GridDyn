/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// debug
// #define DEBUG_IDA

// header files
#include "griddyn/GridDynSimulation.h"
#include "griddyn/MatPowerCostCurve.h"
#include "optimizerInterface.h"
// libraries
#include <array>
#include <bitset>
#include <cstdio>
#include <fstream>
#include <list>
#include <memory>
#include <string>
#include <vector>

namespace griddyn {
// definitions for defining solution mode
/// Available optimization problem types.
enum OptimizationType { DEFAULT_OPTIMIZATION, BIDSTACK, WATER, DCOPF, ACOPF };

// additional flags the controlFlags bitset
/// Operational flags for the optimization simulation.
enum GridDynOptimizationFlags {

};

// for the status flags bitset

// extra local flags
/// Additional flags for optimization setup.
enum GridDynOptimizationExtraFlags {

};

class OptimizationData;
class GridAreaOpt;
class GridOptObject;

/** @brief GridDyn simulation with optimization problem assembly and optimizer management.
 * @ingroup gd_integrations
 */
class GridDynOptimization: public GridDynSimulation, public MatPowerCostCurveProvider {
  public:
    const ModelDescription& getModelDescription() const override;

  protected:
    void executeOpfAction(const GridDynAction& action) override;

    // storageSpace for SUNDIALS solverInterface
    /// Optimizer interfaces associated with the configured optimization modes.
    std::vector<std::shared_ptr<OptimizerInterface>> mOptimizerData;
    /// Root area of the optimization object hierarchy.
    GridAreaOpt* mGridAreaOpt = nullptr;
    /// Default optimization mode name.
    std::string mDefaultOptMode;
    /// Default optimizer implementation name.
    std::string mDefaultOptimizerType = "basic";
    // ---------------solution mode-------------
    // total thread count

    // list of object to PreExecute
    /// Number of optimization constraints.
    int mConstraintCount = 0;
    /// Selected optimization problem type.
    OptimizationType mOptimizationMode;

  public:
    /// Construct a named GridDyn optimization simulation.
    GridDynOptimization(const std::string& simName = "gridDynOptSim_#");
    ~GridDynOptimization();
    CoreObject* clone(CoreObject* obj) const override;

    /// Select the optimization problem type.
    void setOptimizationMode(OptimizationType omode)
    {
        if (omode != DEFAULT_OPTIMIZATION) {
            mOptimizationMode = omode;
        }
    }
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    void setFlag(std::string_view flag, bool val = true) override;
    /// Set an optimization simulation flag.
    void setFlags(size_t param, int val);
    // void get(std::string param,int &val);
    // void get(std::string param, double &val);

    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;
    /** find the economic data for a corresponding grid core object
    @param[in] obj the object for which to find the corresponding economic data
    */
    virtual GridOptObject* getOptimizationObject(CoreObject* obj = nullptr);
    /// Create the optimization object hierarchy needed for the supplied simulation object.
    virtual GridOptObject* makeOptimizationObjectPath(CoreObject* obj);
    const MatPowerCostCurve* matPowerCostCurve(const Generator* generator,
                                               bool reactive = false) const override;
    /// Set a generator cost curve for optimization.
    void setGeneratorCostCurve(Generator* generator,
                               const MatPowerCostCurve& curve,
                               bool reactive = false);
    /// Return the optimizer interface associated with the supplied mode.
    std::shared_ptr<OptimizerInterface> getOptimizerInterface(const OptimizationMode& oMode);
    /// Return the optimizer interface associated with the supplied mode for read-only access.
    std::shared_ptr<const OptimizerInterface>
        getOptimizerInterface(const OptimizationMode& oMode) const;

  protected:
    /// Update or create the optimizer associated with the supplied mode.
    OptimizerInterface* updateOptimizer(const OptimizationMode& oMode);

    // SGS this was unused?
    // void updateOffsets (const OptimizationMode &oMode);

    // void pFlowJacobian(const double state[]);
    /// Access the optimizer data for the supplied mode.
    OptimizerInterface* getOptimizerData(const OptimizationMode& oMode)
    {
        return (mOptimizerData[oMode.offsetIndex].get());
    }

    /// Access the optimizer data for the supplied mode for read-only use.
    const OptimizerInterface* getOptimizerData(const OptimizationMode& oMode) const
    {
        return (mOptimizerData[oMode.offsetIndex].get());
    }

    /// Set the maximum Jacobian storage size for the supplied mode.
    void setMaxJacSize(const OptimizationMode& oMode, count_t ssize)
    {
        mOptimizerData[oMode.offsetIndex]->initializeJacArray(ssize);
    }

  public:
    // void dynInitializeObjects(double initTime, double absInitTime);

    /**
     * Construct and initialize the optimization adapter tree from the same
     * physical GridDyn hierarchy used by power-flow initialization, then size
     * and distribute the numerical optimization variables and constraints.
     */
    void initializeOptimizationModel(const OptimizationMode& oMode,
                                     int setupMode = 1,
                                     std::uint32_t flags = 0);

    /// Assign optimization variable and constraint offsets.
    void setupOptOffsets(const OptimizationMode& oMode, int setupMode);
};

}  // namespace griddyn
