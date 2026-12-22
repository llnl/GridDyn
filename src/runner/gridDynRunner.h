/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "griddyn/gridDynDefinitions.hpp"
#include "griddyn/griddyn-config.h"
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <utility>

#ifndef GRIDDYN_PENDING
#    define GRIDDYN_PENDING (25)
#endif
// forward declaration for CLI::App
namespace CLI {
class App;
}  // namespace CLI

namespace griddyn {
class GridDynSimulation;
class ReaderInfo;
/** @brief Build and run a GridDyn simulation.
 * @ingroup gd_simulation
 */
class GriddynRunner {
  public:
    /** constructor*/
    GriddynRunner();
    /// Construct the runner with an existing GridDyn simulation.
    GriddynRunner(std::shared_ptr<GridDynSimulation> sim);
    /** Destructor*/
    virtual ~GriddynRunner();
    /// Initialize the simulation using a command-line argument string.
    int InitializeFromString(const std::string& cmdargs);

    /**
     * initialize a simulation run from command line arguments.
     @param[in] argc the number of console arguments
     @param[in] argv the actual console arguments
     @param[in] allowUnrecognized set to true to indicate that the unrecognized arguments should be
     allowed
     @return >0 normal stop,  0 normal, <0 error
     */
    virtual int Initialize(int argc, char* argv[], bool allowUnrecognized = false);
    /**
    * initialize a simulation run from command line arguments using a given ReaderInfo structure
    @param[in] argc the number of console arguments
    @param[in] argv the actual console arguments
    @param[in] ReaderInformation the ReaderInfo structure that contains any additional reader
    information
    @return >0 normal stop,  0 normal, <0 error
    @param[in] allowUnrecognized Allow unrecognized command-line arguments.
    */
    int Initialize(int argc,
                   char* argv[],
                   ReaderInfo& ReaderInformation,
                   bool allowUnrecognized = false);
    /** initialization the simulation object so it is ready to run*/
    virtual void simInitialize();
    /**
     * Run simulation to completion
     @return the final time of the simulation
     */
    virtual CoreTime Run();

    /**
    * Run simulation to completion but return immediately
    Query the status and result of the asynchronous call with `getStatus`.
    */
    virtual void RunAsync();

    /**
     * Run simulation up to provided time.   Simulation may
     * return early.
     *
     * @param nextStep maximum time simulation may advance to.
     * @return time simulation successfully advanced to.
     */
    virtual CoreTime Step(CoreTime nextStep);

    /**
     * Run simulation up to provided time.   Simulation may
     * return early.
     *
     * @param time maximum time simulation may advance to.
     */
    virtual void StepAsync(CoreTime time);

    /** get the current execution status of the simulation
    @param[out] timeReturn the simulation time, or its value when the pending operation started
    @return GRIDDYN_PENDING if an asynchronous operation is ongoing otherwise returns the current
    state of the simulation
    @throws The exception from a failed asynchronous operation on its first completed poll.
    */
    virtual int getStatus(CoreTime& timeReturn);
    /**
     * Get the next GridDyn Event time
     *
     * @return the next event time
     */
    CoreTime getNextEvent() const;

    /// Finalize the simulation and recording activity.
    virtual void Finalize();
    /// Reset the runner and return the reset status.
    virtual int Reset();
    /// Reset the runner using the supplied reader information.
    virtual int Reset(ReaderInfo& ReaderInformation);
    /** reset the underlying simulation of a runner*/
    void resetSim(std::shared_ptr<GridDynSimulation> sim) { m_gds = std::move(sim); }
    /** get a pointer to the simulation object*/
    std::shared_ptr<const GridDynSimulation> getSim() const { return m_gds; }

    /// Return a mutable reference to the stored simulation pointer.
    std::shared_ptr<GridDynSimulation>& getSim();
    /** check if the runner is ready for another command */
    virtual bool isReady() const;

  protected:
    /**
     * Stop any active recording associated with the runner.
     */
    void StopRecording(void);

    /// Simulation managed by the runner.
    std::shared_ptr<GridDynSimulation> m_gds;

    /// Wall-clock start time of the simulation run.
    decltype(std::chrono::high_resolution_clock::now()) m_startTime;
    /// Wall-clock stop time of the simulation run.
    decltype(std::chrono::high_resolution_clock::now()) m_stopTime;
    /// Whether the runner operates in event mode.
    bool mEventMode = false;

    /// Build the runner-specific command-line parser.
    virtual std::shared_ptr<CLI::App> generateLocalCommandLineParser(ReaderInfo& ReaderInformation);

    /// Build the common GridDyn command-line parser.
    virtual std::shared_ptr<CLI::App> generateBaseCommandLineParser(ReaderInfo& ReaderInformation);

    /** actually load the command line arguments*/
    int loadCommandArgument(ReaderInfo& ReaderInformation, bool allowUnrecognized);

  protected:
    std::string mExecutablePath;  //!< the executable path from command line arguments
  private:
    CoreTime mAsyncStartTime{0.0};  //!< simulation time before starting the pending operation
    std::future<CoreTime> mAsyncReturn;  //!< future code for the asynchronous operations
    int mArgcValue{0};
    char** mArgValues = nullptr;
    std::string mArgumentString;
};

}  // namespace griddyn
