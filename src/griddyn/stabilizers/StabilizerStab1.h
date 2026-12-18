/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Stabilizer.h"
#include <array>
#include <string>
#include <string_view>

namespace griddyn::stabilizers {
/** PSS/E speed-sensitive stabilizer with a washout and two lead-lag stages. */
class StabilizerStab1: public Stabilizer {
  public:
    /// Construct a power system stabilizer with the supplied object name.
    explicit StabilizerStab1(const std::string& objName = "pssSTAB1_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    using Stabilizer::set;
    void set(std::string_view param, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;

    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& sMode) override;
    void derivative(const IOdata& inputs,
                    const StateData& stateData,
                    double deriv[],
                    const SolverMode& sMode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateData,
                         double update[],
                         const SolverMode& sMode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrixData,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

  private:
    double kOverT = 1.0;
    double T = 10.0;
    double ratio1 = 1.0;
    double T3 = 0.1;
    double ratio2 = 1.0;
    double T4 = 0.1;
    double Hlim = 0.1;
    index_t lead1 = kNullLocation;
    index_t lead2 = kNullLocation;

    // Each stage has a direct input gain and a complementary state gain.
    struct Stage {
        index_t state;
        double time;
        double direct;
        double feedback;
    };
    [[nodiscard]] std::array<Stage, 3> stages() const;
    [[nodiscard]] double evaluate(double speed, const double state[], double rates[]) const;
};
}  // namespace griddyn::stabilizers
