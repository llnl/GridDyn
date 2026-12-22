/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <memory>

namespace griddyn {
class GridDynSimulation;
class SolverInterface;

/** @brief the purpose of this class is to try to recover a valid initial condition for dynamic
 * simulations*/
class dynamicInitialConditionRecovery {
  public:
    /** @brief constructor
    @param[in] gds the GridDynSimulation object to work from
    @param[in] solverData the SolverInterface object to work from
    */
    dynamicInitialConditionRecovery(GridDynSimulation* gds,
                                    std::shared_ptr<SolverInterface> solverData);

    /** @brief virtual destructor*/
    virtual ~dynamicInitialConditionRecovery();

    /** @brief attempt the various fixes in order
    @return RecoveryReturnCodes::more_options if attemptFix can be called again without reset
    RecoveryReturnCodes::out_of_options if no more fix attempts are available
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

    /// Check whether unused initial-condition recovery attempts remain.
    bool hasMoreFixes() const;

  protected:
    int attempt_number = 0;  //!< the current attempt number
    GridDynSimulation* sim;  //!< the gridDynsimulation to work from
    std::shared_ptr<SolverInterface> solver;  //!< the SolverInterface to use

    /// Check network topology, converge the state, and retry the fixed-differential initialization.
    int dynamicFix1();
    /// Attempt to improve convergence by adjusting the state and checking low voltages.
    int dynamicFix2();
    /// Advance one small time step, reset the dynamic model, and retry initialization.
    int dynamicFix3();
    /// Adjust low-voltage disconnection settings when necessary and retry state convergence.
    int dynamicFix4();
    /// Retry the fixed-differential solve after an additional block-iteration pass.
    int dynamicFix5();

    /// Check the current root conditions for low-voltage changes before retrying.
    int lowVoltageCheck();
};

}  // namespace griddyn
