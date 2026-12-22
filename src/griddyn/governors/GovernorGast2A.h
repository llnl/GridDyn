/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../Governor.h"
#include "GovernorSignalHelper.h"
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
/** GAST2A gas turbine with combustion delays and low-value speed/temperature selection. */
class GovernorGast2A final: public Governor {
  public:
    /// Construct a governor model with the supplied object name.
    explicit GovernorGast2A(const std::string& name = "govGAST2A_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Governor::set;
    void set(std::string_view param, double value, units::unit unit = units::defunit) override;
    double get(std::string_view param, units::unit unit = units::defunit) const override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    void residual(const IOdata& inputs,
                  const StateData& data,
                  double residual[],
                  const SolverMode& mode) override;
    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double derivative[],
                    const SolverMode& mode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double update[],
                         const SolverMode& mode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override;
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& mode) override;

  private:
    enum StateIndex {
        speedGovernor,
        valve,
        fuel,
        radiationShield,
        thermocouple,
        temperatureIntegral,
        turbine,
        fuelControlDelay,
        fuelControlDelayRate,
        combustionDelay,
        combustionDelayRate,
        exhaustDelay,
        exhaustDelayRate,
        stateCount
    };
    using Signal = detail::GovernorSignal<stateCount>;
    using Evaluation = detail::GovernorEvaluation<stateCount>;
    struct Diagram {
        Evaluation equations;
        Signal temperatureError;
        Signal speedOutput;
    };
    Diagram
        evaluate(const IOdata& inputs, const double states[], bool trackSpeedLimit = true) const;
    Signal speedDrive(const IOdata& inputs) const;
    static Signal delayOutput(const Signal& input,
                              const double states[],
                              index_t slot,
                              double seconds,
                              Evaluation& result);
    bool boundedSpeedLag() const;
    void resetTemperatureController(double states[], double speedRequest) const;
    void updateLocalEquations(const IOdata& inputs);

    struct Parameters {
        double X = 0.0;
        double Y = 0.05;
        int Z = 1;
        double Etd = 0.02;
        double Tcd = 0.1;
        double Trate = 0.0;
        double T = 0.0;
        double maximum = 1.07;
        double minimum = 0.0;
        double Ecr = 0.01;
        double K3 = 0.77;
        double A = 1.0;
        double B = 0.05;
        double C = 1.0;
        double Tf = 0.4;
        double Kf = 0.0;
        double K5 = 0.2;
        double K4 = 0.8;
        double T3 = 15.0;
        double T4 = 2.5;
        double Tt = 450.0;
        double T5 = 3.3;
        double Af1 = 700.0;
        double Bf1 = 550.0;
        double Af2 = -0.299;
        double Bf2 = 1.3;
        double Cf2 = 0.5;
        double Tr = 955.0;
        double K6 = 0.23;
        double Tc = 955.0;
    } params;
    double effectiveMaximum = 1.07;
    double turbineToMachine = 1.0;
    double speedReference = 0.0;
    double commandGain = 0.0;
};
}  // namespace griddyn::governors
