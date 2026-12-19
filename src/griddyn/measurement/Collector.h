/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../events/EventInterface.hpp"
#include "core/HelperObject.h"
#include "core/ObjectOperatorInterface.hpp"
#include "units/units.hpp"
#include <memory>
#include <string>
#include <utility>
#include <vector>
/** @file
@brief define a classes and information related to data retrieval in griddyn
*/
namespace griddyn {
/** helper data class for defining the information necessary to fully specify and a data grabber*/
class GridGrabberInfo {
  public:
    std::string m_target;  //!< name of the object to target
    std::string field;  //!< the field to record
    std::string rString;  //!< a string defining the recorder
    int column = -1;  //!< (suggestion) which column to stick the data in
    index_t offset = kNullLocation;  //!< the offset to use to numerically pick off the state
    double gain = 1.0;  //!< a multiplier factor for the results
    double bias = 0.0;  //!< a shift factor of the results
    units::unit outputUnits = units::defunit;  //!< which units to output the data
  public:
    GridGrabberInfo() = default;
};

class GridGrabber;
class StateGrabber;

/** @brief Base class for capturing and storing simulation data.
 * @ingroup gd_measurement
 */
class Collector: public HelperObject, public EventInterface, public ObjectOperatorInterface {
  protected:
    count_t mWarningCount = 0;  //!< counter for the number of warnings
    // there is currently a 4 byte gap here
    std::vector<std::string> mWarnList;  //!< listing for the number of warnings
    CoreTime mTimePeriod;  //!< the actual period of the Collector
    CoreTime mRequestedPeriod;  //!< the requested period of the Collector
    CoreTime mStartTime = negTime;  //!< the time to start collecting
    CoreTime mStopTime = maxTime;  //!< the time to stop collecting
    CoreTime mTriggerTime = maxTime;  //!< the next trigger time for the Collector
    CoreTime mInitialTriggerTime =
        timeZero;  //!< configured scheduling origin, retained across resets
    CoreTime mLastTriggerTime = negTime;  //!< the last time the Collector was triggered

    /** data structure to capture the grabbers and location for a specific grabber*/
    class CollectorPoint {
      public:
        std::shared_ptr<GridGrabber>
            mDataGrabber;  //!< the grabber for the data from the object directly
        std::shared_ptr<StateGrabber>
            mStateGrabber;  //!< the grabber for the data from the object state
        int mColumn = -1;  //!< the starting column for the data
        int mRequestedColumn = -1;  //!< explicit column, or -1 for automatic placement
        int mColumnCount = 1;  //!< the number of columns associated with the point
        std::string mColumnName;  //!< the name for the data collected
        /// Associate direct and solver-state grabbers with the requested output columns.
        CollectorPoint(std::shared_ptr<GridGrabber> dg,
                       std::shared_ptr<StateGrabber> sg,
                       int ncol = -1,
                       int ccnt = 1,
                       const std::string& cname = ""):
            mDataGrabber(std::move(dg)), mStateGrabber(std::move(sg)), mColumn(ncol),
            mRequestedColumn(ncol), mColumnCount(ccnt), mColumnName(cname)
        {
        }
    };

    std::vector<CollectorPoint> mPoints;  //!< the data grabbers
    std::vector<double> mData;  //!< vector to grab store the most recent data
    std::vector<double> mVectorBuffer;  //!< reusable scratch space for vector measurements
    count_t mColumns = 0;  //!< the length of the data vector
    bool mRecheck = false;  //!< flag indicating that the recorder should recheck all the fields
    bool mArmed = true;  //!< flag indicating if the recorder is armed and ready to go
    bool mDelayProcess = true;  //!< wait to process recorders until other events have executed
    bool mVectorName = false;  //!< indicator to use vector notation for the name
  public:
    /// Construct a collector with the specified starting time and sampling period.
    Collector(CoreTime time0 = timeZero, CoreTime period = timeOneSecond);
    /// Construct a named collector with default sampling settings.
    explicit Collector(const std::string& collectorName);

    /** duplicate the Collector
    @return a pointer to the clone of the event
    */
    virtual std::unique_ptr<Collector> clone() const;
    /** duplicate the Collector to a valid event
    @param col a pointer to a Collector object
    */
    virtual void cloneTo(Collector* col) const;

    virtual void updateObject(CoreObject* gco,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;

    /** function to grab the data to specific location
    @param[out] outputData the location to place the captured values
    @param[in] outputCount the size of the data storage location
    @return the number of data points stored
    */
    count_t grabData(double* outputData, index_t outputCount);
    virtual ChangeCode trigger(CoreTime time) override;
    /** do a check to check and assign all columns*/
    void recheckColumns();
    CoreTime nextTriggerTime() const override { return mTriggerTime; }
    EventExecutionMode executionMode() const override
    {
        return (mDelayProcess) ? EventExecutionMode::DELAYED : EventExecutionMode::NORMAL;
    }

    /// Register a component grabber at the requested or next automatic data column.
    virtual void add(std::shared_ptr<GridGrabber> ggb, int requestedColumn = -1);
    /// Register a state grabber at the requested or next automatic data column.
    virtual void add(std::shared_ptr<StateGrabber> sst, int requestedColumn = -1);
    /// Construct measurement grabbers from the supplied field definition and reference object.
    virtual void add(const GridGrabberInfo& gdRI, CoreObject* obj);
    /// Add fields identified by an expression relative to the supplied object.
    virtual void add(std::string_view field, CoreObject* obj);
    /// Register paired direct and solver-state measurements for the same data columns.
    virtual void add(std::shared_ptr<GridGrabber> ggb,
                     std::shared_ptr<StateGrabber> sst,
                     int requestedColumn = -1);

    bool isArmed() const override { return mArmed; }

    using HelperObject::set;
    virtual void set(std::string_view param, double val) override;
    virtual void setFlag(std::string_view flag, bool val) override;

    /// Advance the next trigger time if the supplied time is later.
    virtual void setTime(CoreTime time);

    virtual CoreObject* getObject() const override;

    virtual void getObjects(std::vector<CoreObject*>& objects) const override;
    /** flush the buffer to a file or other sink*/
    virtual void flush();
    /** get a name or description associated with the sink of the data*/
    virtual const std::string& getSinkName() const;

    /** the the most recent value associated with a particular column
    @param[in] column the column of the data to get
    @return the most recent value
    */
    double getValue(index_t column) const
    {
        return isValidIndex(column, mData) ? mData[column] : kNullVal;
    }
    /** get a list of all the descriptions of the columns */
    virtual std::vector<std::string> getColumnDescriptions() const;
    /** get the current warning count*/
    count_t getWarningCount() const { return mWarningCount; }
    /** get a list of the warnings that were generated on construction
    @return a vector of the warnings
    */
    const std::vector<std::string>& getWarnings() const { return mWarnList; }
    /** erase the warning list*/
    void clearWarnings()
    {
        mWarnList.clear();
        mWarningCount = 0;
    }

    /** clear all grabbers from the Collector*/
    virtual void reset();
    /** get the number of points in the Collector*/
    count_t numberOfPoints() const { return static_cast<count_t>(mPoints.size()); }

  protected:
    /// Reset the collector's sampling schedule.
    void resetSchedule();
    /** callback intended more for derived classes to indicate that a dataPoint has been added*/
    virtual void dataPointAdded(const CollectorPoint& cp);
    /** get a column number, the requested column is a request only
    *@param[in] requestedColumn the column that is being requested
    @return the actual column granted*/
    int getColumn(int requestedColumn) const;

    /// Update the required column count based on the requested output location.
    void updateColumns(int requestedColumn);
    /// Store a diagnostic warning in the collector's warning list.
    void addWarning(const std::string& warnMessage)
    {
        mWarnList.push_back(warnMessage);
        ++mWarningCount;
    }
    /// Move a diagnostic warning into the collector's warning list.
    void addWarning(std::string&& warnMessage)
    {
        mWarnList.push_back(warnMessage);
        ++mWarningCount;
    }
};

/** @brief make a Collector from a string
@param[in] type the type of Collector to create
@param[in] name Name of the collector to create.
@return The new collector.
*/
std::unique_ptr<Collector> makeCollector(std::string_view type, const std::string& name = "");

}  // namespace griddyn
