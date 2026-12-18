/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Collector.h"
#include "gmlc/utilities/TimeSeriesMulti.hpp"
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
/** @brief Collect and save simulation data using the Collector interface.
 * @ingroup gd_measurement
 */
class Recorder: public Collector {
  protected:
    CoreTime mLastSaveTime = negTime;  //!< the last time the recorder saved to file
    size_t mSavedSamples = 0;  //!< buffered samples already written to the configured sink
    gmlc::utilities::TimeSeriesMulti<double, CoreTime> mDataset;  //!< the actual time series data
    std::string mFileName;  //!< the fileName to store the data
    std::string mDirectory;  //!< the directory to generate the specified file

    bool mFirstTrigger = true;  //!< flag indicating that the recorder has not been triggered yet
    bool mLayoutChanged = false;  //!< signals changed since the recording schema was established
    std::int16_t mPrecision = -1;  //!< precision for writing text files.
    count_t mAutosave =
        0;  //!< flag indicating the recorder should autosave after the given number of points
    unsigned mHdf5Compression = 0;  //!< lossless HDF5 compression, 0 off or 1-9 deflate
  public:
    /// Construct a recorder with the supplied start time and sampling interval.
    Recorder(CoreTime time0 = timeZero, CoreTime period = 1.0);
    /// Construct a named recorder with default sampling settings.
    explicit Recorder(const std::string& name);
    /** destructor will attempt to save the data*/
    ~Recorder();

    virtual std::unique_ptr<Collector> clone() const override;
    /** duplicate the Collector to a valid event
    @param[in] col pointer to a Collector object
    */
    virtual void cloneTo(Collector* col) const override;

    virtual ChangeCode trigger(CoreTime time) override;
    void updateObject(CoreObject* object,
                      ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;

    /** save the data to a file (.h5/.hdf5 selects the shared HDF5 format)
    @param[in] fileName the name of the file to save the data to
    */
    void saveFile(const std::string& fileName = "");
    /** set the total number of points the recorder has allocated space for
    @param span the total time period the recorder can save space for
    */
    void setSpace(CoreTime span);
    /** tell the recorder to allocate space for an additional period of time
    @param span the total time period the recorder can save space for
    */
    void addSpace(CoreTime span);

    void set(std::string_view param, double val) override;
    /// Set a string-valued recorder configuration property.
    void set(std::string_view param, std::string_view val) override;

    virtual void flush() override;
    virtual const std::string& getSinkName() const override;
    /** get the current filename
    @return a const string reference to the name of the file*/
    const std::string& getFileName() const { return mFileName; }
    /** get the current target directory
    @return a const string reference to the name of the directory*/
    const std::string& getDirectory() const { return mDirectory; }
    /** reset the recorder
    @details clears all the stored data
    */
    void reset() override;

    /** get the underlying timeSeries object*/
    const auto& getTimeSeries() const { return mDataset; }
    /** get a vector of the time data*/
    const std::vector<CoreTime>& getTime() const { return mDataset.time(); }

    /** get a vector of the stored data for a particular column
    @param[in] col the column of data to request
    */
    const std::vector<double>& getData(count_t col) const
    {
        if (std::cmp_greater_equal(col, mDataset.columns())) {
            throw std::out_of_range("recorder column index");
        }
        return mDataset.data(col);
    }

  protected:
    void dataPointAdded(const CollectorPoint& point) override;

  private:
    std::uint64_t mHdf5Samples = 0;
    bool mHdf5Started = false;
    bool mUnsafeAppend = false;  //!< a failed append could not be rolled back

    void resetOutput();
    void saveHdf5(const std::string& fileName, bool configuredSink);
    /** generate the field names for the data set*/
    void fillDatasetFields();
};

}  // namespace griddyn
