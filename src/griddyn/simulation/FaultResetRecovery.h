/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <memory>
#include <vector>

namespace griddyn {
class GridDynSimulation;
class SolverInterface;

enum class ResetLevels;

/** @brief the purpose of this class is to try to recover a valid initial condition for dynamic
 * simulations*/
class faultResetRecovery {
  protected:
    std::vector<double>
        initVolts;  //!< Voltage values saved before the fault-reset recovery attempts.

  public:
    /** @brief enumeration describing possible return options
     */
    enum class RecoveryReturnCodes {
        MORE_OPTIONS,
        OUT_OF_OPTIONS,
    };

    /** @brief constructor
    @param[in] gds the GridDynSimulation object to work from
    @param[in] solverData the SolverInterface object to work from
    */
    faultResetRecovery(GridDynSimulation* gds, std::shared_ptr<SolverInterface> solverData);

    /** @brief virtual destructor*/
    virtual ~faultResetRecovery();

    /** @brief attempt the various fixes in order
    @return FUNCTION_EXECUTION_SUCCESS only after a successful solve and voltage check;
    a negative error code if all remaining strategies fail.
    */
    virtual int attemptFix();

    /** @brief reset the fix counter so it can try again*/
    void reset();
    /** @brief update recovery mechanism to use a different solver
    @param[in] solverData the new solver Data object to use
    */
    void updateInfo(std::shared_ptr<SolverInterface> solverData);

    /** @brief return the number of attempts taken so far
    @return the number of attempts
    */
    int attempts() const;
    /// Check whether further fault-reset recovery attempts remain.
    bool hasMoreFixes() const;

    /** Seed low bus voltages before a fault recovery solve. */
    static void seedVoltageGuess(GridDynSimulation& simulation, SolverInterface& solver);

  protected:
    int attempt_number = 0;  //!< the current attempt number
    GridDynSimulation* sim;  //!< the gridDynsimulation to work from
    std::shared_ptr<SolverInterface> solver;  //!< the SolverInterface to use

    /// Reset low-voltage model state and handle resulting solver changes.
    int faultResetFix1();
    /// Apply the supplied reset level and rebuild the state guess before retrying.
    int faultResetFix2(ResetLevels rlevel);
    /// Retry recovery while incrementally raising the voltage state guesses.
    int faultResetFix3();
};

}  // namespace griddyn
