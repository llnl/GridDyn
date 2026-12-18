/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../paradae/equations/EqGridDyn.h"
#include "../paradae/equations/Equation.h"
#include "../paradae/math/paradaeArrayData.h"
#include "../paradae/problems/ODEProblem.h"
#include "griddyn/solvers/SolverInterface.h"
#include <memory>
#include <string>
#include <vector>

namespace griddyn::braid {
using griddyn::paradae::Equation;
using griddyn::paradae::MapParam;
using griddyn::paradae::ODEProblem;
using griddyn::paradae::Real;

/** @brief class implementing XBraid algorithms for power system DAEs
 */
class braidSolver: public SolverInterface {
  private:
    std::vector<double> state;  //!< state data/
    std::vector<double> deriv;  //!< temp state data location 1
    std::vector<double> state2;  //!< temp state data location 2
    std::vector<double> type;  //!< type data
    CoreTime deltaT = 0.005;  //!< the default time step
    CoreTime tStart = 0.0;  //!< the start time
    std::string configFile{
        "braid_params.ini"};  //!< file containing additional braid configuration data
    std::vector<double>
        discontinuities;  //<! vector containing any known event (discontinuity) locations
  public:
    /** @brief default constructor*/
    explicit braidSolver(const std::string& objName = "braid");
    /** alternate constructor to feed to solverInterface
@param[in] gds  the GridDynSimulation to link to
@param[in] sMode the SolverMode to solve with
*/
    braidSolver(GridDynSimulation* gds, const SolverMode& sMode);

    /// Equation integrated by the XBraid solver interface.
    Equation* equation = nullptr;

    virtual std::unique_ptr<SolverInterface> clone(bool fullCopy = false) const override;

    virtual void cloneTo(SolverInterface* si, bool fullCopy = false) const override;
    double* stateData() noexcept override;
    double* derivData() noexcept override;
    double* typeData() noexcept override;

    const double* stateData() const noexcept override;
    const double* derivData() const noexcept override;
    const double* typeData() const noexcept override;
    virtual void allocate(count_t size, count_t numroots = 0) override;
    virtual void initialize(CoreTime t0) override;

    [[nodiscard]] const Description& getSolverDescription() const override;
    using SolverInterface::set;
    void set(std::string_view param, std::string_view val) override;

    virtual int calcIC(CoreTime t0, CoreTime tstep0, IcModes mode, bool constraints) override;

    virtual int
        solve(CoreTime tStop, CoreTime& tReturn, StepMode stepMode = StepMode::NORMAL) override;
    /** execute the braid solve*/
    virtual int runBraid(ODEProblem* ode, MapParam* param, Real*& timegrid, int Ngridpoints);
    virtual void getRoots() override;
};
}  // namespace griddyn::braid
