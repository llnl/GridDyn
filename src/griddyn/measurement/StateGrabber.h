/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridComponent.h"
#include "../events/EventInterface.hpp"
#include "core/ObjectOperatorInterface.hpp"
#include "utilities/functionInterpreter.h"
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
/** @file
@brief define a state Grabber object to retrieve data from a state information
*/
namespace griddyn {
/// Callback for assembling a measurement's first derivatives with respect to the solver state.
using objJacFunction = std::function<void(GridComponent* comp,
                                          const StateData& stateDataValue,
                                          MatrixData<double>& matrixDataValue,
                                          const SolverMode& sMode)>;
/// Callback for evaluating a scalar measurement against solver state data.
using objStateGrabberFunction = std::function<
    double(GridComponent* comp, const StateData& stateDataValue, const SolverMode& sMode)>;

/** define if the grabber can compute the Jacobian information*/
enum class JacobianMode {
    NONE,  //!< no Jacobian computed
    DIRECT,  //!< the result is a state directly
    COMPUTED,  //!< the Jacobian needs to be computed
};

/**class for grabbing a subset of fields directly from the state vector for performing certain
 * calculations
 */
class StateGrabber: public ObjectOperatorInterface {
  public:
    std::string field;  //!< name of the field to capture

    units::unit outputUnits = units::defunit;  //!< desired output units
    units::unit inputUnits = units::defunit;  //!< units of the input
    index_t offset = kInvalidLocation;  //!< the state offset location
    bool loaded = false;  //!< flag indicating the grabber is loaded
    bool vectorGrab = false;  //!< selects a vector instead of one scalar
    bool cacheUpdateRequired =
        false;  //!< flag indicating that the cache should be updated before the call
    double gain = 1.0;  //!< multiplier on the input
    double bias = 0.0;  //!<  bias on the input

  protected:
    JacobianMode jacMode = JacobianMode::NONE;  //!< the mode of the Jacobian calculation
    GridComponent* cobj = nullptr;  //!< the target object
    objStateGrabberFunction fptr;  //!< the functional to grab the data
    objJacFunction jacIfptr;  //!< the functional to compute the Jacobian
    index_t prevIndex = kInvalidLocation;  //!< temporary storage of the previous index
  public:
    StateGrabber() = default;
    /// Construct a solver-state grabber for the supplied model.
    explicit StateGrabber(CoreObject* obj);

    /// Construct a solver-state grabber for a named field on the supplied model.
    StateGrabber(std::string_view fld, CoreObject* obj);
    /// Construct a grabber selecting the specified state offset on the model.
    StateGrabber(index_t noffset, CoreObject* obj);
    /** clone the grabber*/
    virtual std::unique_ptr<StateGrabber> clone() const;
    /** clone a grabber to another grabber
    @param[in] ggb a pointer to a grabber to clone to
    */
    virtual void cloneTo(StateGrabber* ggb) const;

    /** update the target field of a grabber
    @param[in] fld the new target string of a grabber
    */
    virtual void updateField(std::string_view fld);
    /** retrieve the target data associated with a grabber
    @param[in] stateDataValue the StateData to grab the data from
    @param[in] sMode the solver mode associated with the StateData*/
    virtual double grabData(const StateData& stateDataValue, const SolverMode& sMode);
    /// Evaluate a vector measurement from the current solver state when supported by the grabber.
    virtual void grabVectorData(const StateData& stateDataValue,
                                const SolverMode& sMode,
                                std::vector<double>& values);
    /** Derivative of one vector element, written to row zero. */
    virtual void outputVectorPartialDerivatives(const StateData& data,
                                                MatrixData<double>& matrix,
                                                const SolverMode& mode,
                                                size_t element);
    /// Return descriptions of the measurement columns represented by the grabber.
    virtual void getDesc(stringVec& descriptions) const;
    /** compute the partial derivatives of a grabber
    @param[in] stateDataValue the StateData for computing the information
    @param[in] matrixDataValue the  matrix to store the computed Jacobian information into
    @param[in] sMode the SolverMode associated with the StateData*/
    virtual void outputPartialDerivatives(const StateData& stateDataValue,
                                          MatrixData<double>& matrixDataValue,
                                          const SolverMode& sMode);
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    virtual CoreObject* getObject() const override;
    virtual void getObjects(std::vector<CoreObject*>& objects) const override;
    /** get the Jacobian abilities of a grabber*/
    JacobianMode getJacobianMode() const { return jacMode; }

  protected:
    /** load bus specific grabber info*/
    void busLoadInfo(std::string_view fld);
    /** load link specific grabber info*/
    void linkLoadInfo(std::string_view fld);
    /** load relay specific grabber info*/
    void relayLoadInfo(std::string_view fld);
    /** load GridSecondary-specific grabber info*/
    void secondaryLoadInfo(std::string_view fld);
    /** load area specific grabber info*/
    void areaLoadInfo(std::string_view fld);
    /** load generic object info*/
    void objectLoadInfo(std::string_view fld);
};

/// Solver-state measurement function paired with the units of its return value.
using fstateobjectPair = std::pair<
    std::function<double(GridComponent*, const StateData& stateDataValue, const SolverMode& sMode)>,
    units::unit>;

/** construct a vector of state grabbers from a specific command string
@param[in] command the string command to generate the grabbers
@param[in] obj the root object to start any searches from
@return a vector of unique_ptrs to stateGrabbers containing all the generated grabbers
*/
std::vector<std::unique_ptr<StateGrabber>> makeStateGrabbers(std::string_view command,
                                                             CoreObject* obj);

/** @brief Select a scalar field or a supported area/simulation field vector.
 * @param field Single field name or alias; not a formula or field list.
 * @param object Target supplying the field; must outlive the returned reader.
 * @return Owned reader. Check loaded and getJacobianMode() separately: a readable
 *         value does not imply solver derivatives are available.
 *
 * Supported area vectors reuse scalar state readers in nested-area-first order.
 * Their membership binds at setup or retargeting; refresh it after topology
 * changes. Other selections use the ordinary scalar StateGrabber path.
 * @see makeStateGrabbers
 */
std::unique_ptr<StateGrabber> createStateGrabber(std::string_view field, CoreObject* object);

/**
class with an additional capability of a totally custom function grabber call
*/
class CustomStateGrabber: public StateGrabber {
  public:
    CustomStateGrabber() = default;
    /// Construct a custom state grabber for the supplied grid component.
    explicit CustomStateGrabber(GridComponent* comp);
    virtual std::unique_ptr<StateGrabber> clone() const override;
    virtual void cloneTo(StateGrabber* ggb) const override;
    /** set the custom grabber function
    @param[in] nfptr the custom function for grabbing a state value
    */
    void setGrabberFunction(objStateGrabberFunction nfptr);
    /** set the custom Jacobian function related to a state Grabber
    @param[in] nJfptr the custom function for generating Jacobian information for a StateGrabber
    */
    void setGrabberJacFunction(objJacFunction nJfptr);
};

/** function operation on a state grabber*/
class StateFunctionGrabber: public StateGrabber {
  public:
  protected:
    std::shared_ptr<StateGrabber>
        bgrabber;  //!< the grabber that gets the data that the function operates on
    std::string function_name;  //!< the name of the function
    function1_t opptr = nullptr;  //!< function object
    function1_t dopptr = nullptr;  //!< derivative function object

  public:
    StateFunctionGrabber() = default;
    /// Construct a state grabber that applies a named function to the underlying measurement.
    StateFunctionGrabber(std::shared_ptr<StateGrabber> ggb, std::string func);
    virtual std::unique_ptr<StateGrabber> clone() const override;
    virtual void cloneTo(StateGrabber* ggb) const override;
    virtual double grabData(const StateData& stateDataValue, const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(const StateData& stateDataValue,
                                          MatrixData<double>& matrixDataValue,
                                          const SolverMode& sMode) override;
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    virtual CoreObject* getObject() const override;
    virtual void updateField(std::string_view fld) override;
    void getObjects(std::vector<CoreObject*>& objects) const override;
};

/** a state grabber with operation or two argument functions*/
class StateOpGrabber: public StateGrabber {
  protected:
    std::shared_ptr<StateGrabber> bgrabber1;  //!< grabber 1 as the first argument
    std::shared_ptr<StateGrabber> bgrabber2;  //!< grabber 2 as the second argument
    std::string op_name;  //!< the name of the operation
    function2_t opptr = nullptr;  //!< function pointer for a two argument function

  public:
    /** default constructor*/
    StateOpGrabber() = default;
    /** construct from two state grabbers and a operation*/
    StateOpGrabber(std::shared_ptr<StateGrabber> ggb1,
                   std::shared_ptr<StateGrabber> ggb2,
                   std::string operationName);
    virtual std::unique_ptr<StateGrabber> clone() const override;
    virtual void cloneTo(StateGrabber* ggb) const override;
    virtual double grabData(const StateData& stateDataValue, const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(const StateData& stateDataValue,
                                          MatrixData<double>& matrixDataValue,
                                          const SolverMode& sMode) override;
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    /** overload for updating an object to a specific number of the underlying stateGrabbers
    @param[in] obj the new targetObject
    @param[in] num the index of the underlying state grabber to update
    */
    void updateObject(CoreObject* obj, int num);
    virtual CoreObject* getObject() const override;
    virtual void updateField(std::string_view opName) override;
    void getObjects(std::vector<CoreObject*>& objects) const override;
};

}  // namespace griddyn
