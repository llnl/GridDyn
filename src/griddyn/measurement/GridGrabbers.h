/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../gridDynDefinitions.hpp"
#include "core/ObjectOperatorInterface.hpp"
#include "units/units.hpp"
#include "utilities/functionInterpreter.h"
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
class gridCore;

// TODO(phlpt): Make more of the parameters protected.
/** @brief Extract a value directly from a target simulation object.
 *
 * The grabber stores the target object and a function to extract its data. Gain and bias provide
 * a linear transformation of the result.
 * @ingroup gd_measurement
 */
class GridGrabber: public ObjectOperatorInterface {
  public:
    std::string field;  //!< the target field that is being grabbed
    // TODO(phlpt): Convert this flag group to a bitset.
    bool loaded = false;  //!< flag if the grabber is loaded
    bool vectorGrab = false;  //!< flag if the grabber is meant to grab a vector of data
    bool clonable = true;  //!< flag indicating if the grabber is clonable
    bool customDesc = false;  //!< flag indicating the grabber uses a custom description
    units::unit outputUnits = units::defunit;  //!< the desired input units of the grabber
    units::unit inputUnits = units::defunit;  //!< the units of the actual grabbed data
    double gain = 1.0;  //!< gain multiplier on the output data
    double bias = 0.0;  //!< bias shift on the output
  protected:
    /// Apply unit conversion, gain, and bias to the sampled vector in place.
    void scaleVector(std::vector<double>& values, bool convertUnits = true) const;
    mutable std::string mDescription;  //!< a description of the grabber
    CoreObject* mObject = nullptr;  //!< the target core object to grab the data from
    std::function<double(CoreObject*)>
        mGrabberFunction;  //!< operation function to grab a single data element
    std::function<void(CoreObject*, std::vector<double>&)>
        mVectorGrabberFunction;  //!< operation function to grab a vector of data
    std::function<void(CoreObject*, stringVec&)>
        mVectorDescriptionFunction;  //!< function to grab a vector of strings corresponding to the
                                     //!< vector of data
  public:
    /// Construct a grabber for a field whose source object can be assigned later.
    explicit GridGrabber(std::string_view fld = {});

    /// Construct a grabber for a field on the supplied object.
    GridGrabber(std::string_view fld, CoreObject* obj);

    virtual ~GridGrabber() = default;
    /** clone function
     *@return A unique pointer to the cloned GridGrabber*/
    virtual std::unique_ptr<GridGrabber> clone() const;
    /** cloneTo function
     *@param[in] ggb a pointer to another GridGrabber function to clone the data to
     */
    virtual void cloneTo(GridGrabber* ggb) const;
    /** update the field of grabber
     *@param[in]  fld the new field to capture
     *@throw unrecognized parameter exception*/
    virtual void updateField(std::string_view fld);
    /** actually go and get the data
     *@return the value produced by the grabber*/
    virtual double grabData();
    /** @brief grab a vector of data
     *@param[out] vdata the vector to store the data in
     */
    virtual void grabVectorData(std::vector<double>& vdata);
    /** @brief get the descriptions of the data
     *@param[out] descriptions the list of descriptions
     **/
    virtual void getDesc(std::vector<std::string>& descriptions) const;
    /** get the current time associated with the grabber*/
    virtual CoreTime getTime() const;
    /** get a single description of the grabber*/
    virtual const std::string& getDesc() const;
    /** set the description text*/
    void setDescription(const std::string& newDesc)
    {
        mDescription = newDesc;
        customDesc = true;
    }
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    virtual CoreObject* getObject() const override;
    virtual void getObjects(std::vector<CoreObject*>& objects) const override;

  protected:
    /** Prepare a field without evaluating its generic getter. */
    bool prepareField(std::string_view fld);
    /** @brief generate the description(s)*/
    virtual void makeDescription() const;
    /** @brief check if the grabber is ready to actually grab data
     * @return true if it is ready, false otherwise
     */
    virtual bool checkIfLoaded();
};

/** custom grabber function class
 */
class CustomGrabber: public GridGrabber {
  public:
    std::unique_ptr<GridGrabber> clone() const override;
    /// Install a custom scalar retrieval function with the given field name.
    void setGrabberFunction(std::string_view fld, std::function<double(CoreObject*)> nfptr);
    /// Install a custom vector retrieval function.
    void setGrabberFunction(std::function<void(CoreObject*, std::vector<double>&)> nVptr);

  protected:
    virtual bool checkIfLoaded() override;
};
/** create a grabber from a field and object pointer
@param[in] fld the target field to grab
@param[in] obj the target object (can be nullptr if specified later)*/
std::unique_ptr<GridGrabber> createGrabber(std::string_view fld, CoreObject* obj);

/** create a grabber from an offset and object pointer
@param[in] noffset the index into a local state storage
@param[in] obj the target object (can be nullptr if specified later)*/
std::unique_ptr<GridGrabber> createGrabber(int noffset, CoreObject* obj);

std::vector<std::unique_ptr<GridGrabber>> makeGrabbers(std::string_view command, CoreObject* obj);

/** class defining a function operator on grabber*/
class FunctionGrabber: public GridGrabber {
  protected:
    std::shared_ptr<GridGrabber> mBaseGrabber;  //!< the underlying grabber to get the data
    std::string mFunctionName;  //!< the name of the function
    function1_t mFunctionPtr = nullptr;  //!< the function operation on the data
    vector_function1_t mVectorFunctionPtr =
        nullptr;  //!< the function to call to get a vector of data
    std::vector<double> mTempArray;  //!< temporary array data location

  public:
    FunctionGrabber() = default;
    /// Construct a grabber that applies a named function to the supplied underlying grabber.
    FunctionGrabber(std::shared_ptr<GridGrabber> ggb, std::string_view func);
    virtual std::unique_ptr<GridGrabber> clone() const override;
    virtual void cloneTo(GridGrabber* ggb) const override;
    virtual double grabData() override;
    virtual void grabVectorData(std::vector<double>& vdata) override;
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    virtual CoreObject* getObject() const override;
    virtual void getObjects(std::vector<CoreObject*>& objects) const override;
    virtual void updateField(std::string_view fld) override;
    using GridGrabber::getDesc;
    virtual void getDesc(std::vector<std::string>& descriptions) const override;
    virtual CoreTime getTime() const override;

  protected:
    void makeDescription() const override;
    virtual bool checkIfLoaded() override;
};

/** class implementing a operation on two grabbers */
class OpGrabber: public GridGrabber {
  protected:
    std::shared_ptr<GridGrabber> mBaseGrabber1;  //!< grabber 1
    std::shared_ptr<GridGrabber> mBaseGrabber2;  //!< grabber 2
    std::string mOperationName;  //!< the name of the 2 argument operation
    function2_t mFunctionPtr = nullptr;  //!< the function pointer to the operation
    vector_function2_t mVectorFunctionPtr =
        nullptr;  //!< function pointer to a vector grab operation
    /// Scratch arrays used when evaluating both sides of a vector operation.
    std::vector<double> mTempArray1, mTempArray2;  //!< temporary arrays for processing the data
  public:
    OpGrabber() = default;
    /// Construct a grabber applying the specified binary operator to two underlying grabbers.
    OpGrabber(std::shared_ptr<GridGrabber> ggb1, std::shared_ptr<GridGrabber> ggb2, std::string op);
    virtual std::unique_ptr<GridGrabber> clone() const override;
    virtual void cloneTo(GridGrabber* ggb) const override;
    virtual double grabData() override;
    virtual void grabVectorData(std::vector<double>& vdata) override;
    virtual void updateObject(CoreObject* obj,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    /** update a specific object
     *@param[in] obj  the new object
     *@param[in] num  1 for updating bgrabber 1 2 for bgrabber 2
     */
    virtual void updateObject(CoreObject* obj, int num);
    virtual CoreObject* getObject() const override;
    virtual void getObjects(std::vector<CoreObject*>& objects) const override;
    virtual void updateField(std::string_view fld) override;
    using GridGrabber::getDesc;

    virtual void getDesc(std::vector<std::string>& descriptions) const override;
    virtual CoreTime getTime() const override;

  protected:
    void makeDescription() const override;
    virtual bool checkIfLoaded() override;
};

}  // namespace griddyn
