/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Link.h"
#include <array>
#include <limits>
#include <string>
#include <utility>

namespace griddyn::links {

/**
 * @brief Scheduled DC transfer between two AC terminals.
 *
 * Used for MATPOWER ``dcline`` and the PSS/E RAW VSC terminal equivalent.
 * Active terminal powers follow the schedule and affine loss. A regulated
 * PQ terminal has a reactive power variable, a voltage setpoint, and optional
 * reactive power limits. A reader selects at most one voltage controller per
 * PQ bus. Other terminals use the specified reactive flow.
 */
class RawDcLine final: public Link {
  private:
    double fromVoltageTarget = 1.0;
    double toVoltageTarget = 1.0;
    double fromReactivePower = 0.0;
    double toReactivePower = 0.0;
    double constantLossMW = 0.0;
    using ReactiveLimits = std::pair<double, double>;
    static constexpr double unbounded = std::numeric_limits<double>::infinity();
    std::array<ReactiveLimits, 2> reactiveLimits{
        {{-unbounded, unbounded}, {-unbounded, unbounded}}};
    std::pair<double, double> activeLimits{-unbounded, unbounded};
    bool controlFromVoltage = false;
    bool controlToVoltage = false;

    index_t fromReactiveOffset(const SolverMode& sMode) const;
    index_t toReactiveOffset(const SolverMode& sMode) const;
    void updateTerminalFlows();

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a DC transmission line for the RAW reader's power-flow representation.
    explicit RawDcLine(const std::string& objName = "rawdcline_$");
    CoreObject* clone(CoreObject* obj = nullptr) const override;

    /** Set bounds on reactive power drawn from an AC terminal in system per unit. */
    void setReactiveLimits(index_t terminal, double minimum, double maximum);
    /// Return the minimum and maximum reactive power limits at the requested terminal.
    std::pair<double, double> getReactiveLimits(index_t terminal) const;

    /** Retain the MATPOWER active power bounds in MW for case export. */
    void setActiveLimits(double minimum, double maximum);
    /// Return the active power bounds for the DC line.
    std::pair<double, double> getActiveLimits() const { return activeLimits; }

    using Link::set;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;

    void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    StateSizes localStateSizes(const SolverMode& sMode) const override;
    count_t localJacobianCount(const SolverMode& sMode) const override;

    void updateLocalCache() override;
    void updateLocalCache(const IOdata& inputs,
                          const StateData& stateDataValue,
                          const SolverMode& sMode) override;
    using Link::getOutputs;
    IOdata getOutputs(id_type_t busId,
                      const StateData& stateDataValue,
                      const SolverMode& sMode) const override;
    using Link::outputPartialDerivatives;
    void outputPartialDerivatives(id_type_t busId,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const SolverMode& sMode) override;
    count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateDataValue,
                          MatrixData<double>& matrixDataValue,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    void residual(const IOdata& inputs,
                  const StateData& stateDataValue,
                  double resid[],
                  const SolverMode& sMode) override;
    void setState(CoreTime time,
                  const double state[],
                  const double dstateDt[],
                  const SolverMode& sMode) override;
    void guessState(CoreTime time,
                    double state[],
                    double dstateDt[],
                    const SolverMode& sMode) override;
};

}  // namespace griddyn::links
