/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridSubModel.h"
#include <array>
#include <string>
#include <vector>

namespace griddyn {
struct ControlSignalDerivative;

/** Four torsional masses coupled to the synchronous generator's existing rotor. */
class Shaft5 final: public GridSubModel {
  public:
    /// Standard input positions for the rotor and turbine shaft model.
    enum Input : index_t { ROTOR_ANGLE, ROTOR_SPEED, TURBINE_TORQUE, INPUT_COUNT };

    /// Construct the five-mass shaft model.
    explicit Shaft5(const std::string& name = "shaft5_$");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    using GridSubModel::set;
    void set(std::string_view param, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;

    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double deriv[],
                    const SolverMode& mode) override;
    void residual(const IOdata& inputs,
                  const StateData& data,
                  double resid[],
                  const SolverMode& mode) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& mode) override;
    void updateLocalCache(const IOdata& inputs,
                          const StateData& data,
                          const SolverMode& mode) override;

    using GridSubModel::getOutput;
    double getOutput(const IOdata& inputs,
                     const StateData& data,
                     const SolverMode& mode,
                     index_t output = 0) const override;
    index_t getOutputLoc(const SolverMode&, index_t = 0) const override { return kNullLocation; }
    const std::vector<stringVec>& outputNames() const override;
    /// Append rotor torque sensitivities using the current mode and rotor state locations.
    void appendTorqueDerivatives(const SolverMode& mode,
                                 index_t rotorAngleLoc,
                                 index_t rotorSpeedLoc,
                                 std::vector<ControlSignalDerivative>& terms) const;

  private:
    // Each internal angle is followed by its speed. The rotor is supplied by the host.
    enum State : index_t {
        DHP = 0,
        WHP,
        DIP,
        WIP,
        DLP,
        WLP,
        DEX,
        WEX,
        STATE_COUNT,
        ROTOR = STATE_COUNT
    };

    struct Section {
        index_t left;
        index_t right;
        double stiffness;
        double damping;
    };

    double mHP = 0.092;
    double mIP = 0.156;
    double mLP = 0.858;
    double mEX = 0.068;
    double kHP = 19.303;
    double kIP = 34.929;
    double kLP = 52.038;
    double kEX = 1.55;
    double dHP = 0.0;
    double dIP = 0.0;
    double dLP = 0.0;
    double dEX = 0.0;
    double d12 = 0.0;
    double d23 = 0.0;
    double d34 = 0.0;
    double d45 = 0.0;

    std::array<Section, 4> sections() const;
    std::array<double, STATE_COUNT> rates(const IOdata& inputs, const double state[]) const;
};
}  // namespace griddyn
