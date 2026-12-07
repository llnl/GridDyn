/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "griddyn/relays/BusMeasurementSensor.h"
#include <array>
#include <span>
#include <string>
#include <vector>

namespace griddyn {

/** Shared WECC plant controller. Each pair of outputs is a device's P and Q/V increment. */
class REPCB final: public BusMeasurementSensor {
  public:
    struct Parameters {
        double tfltr = 0.02, kp = 0.0, ki = 1.0, tft = 0.0, tfv = 0.05;
        bool voltageControl = true;
        double vfrz = 0.7, rc = 0.0, xc = 0.0, kc = 0.0;
        bool lineDropCompensation = false;
        double emax = 0.1, emin = -0.1, dbd = 0.0, qmax = 1.0, qmin = -1.0;
        double kpg = 0.0, kig = 1.0, tp = 0.05, fdbd1 = 0.0, fdbd2 = 0.0;
        double femax = 1.0, femin = -1.0, pmax = 1.0, pmin = -1.0;
        double tlag = 0.05, ddn = 0.0, dup = 0.0;
        bool frequencyControl = false;
        double mvaBase = 0.0;
    };

    struct Device {
        double kw = 1.0, kz = 1.0, tw = 0.0;
    };

    explicit REPCB(const std::string& name = "REPCB_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    using BusMeasurementSensor::set;
    void set(std::string_view field, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view field, units::unit unitType = units::defunit) const override;
    void configure(GridBus& regulatedBus,
                   index_t otherBranchBus,
                   index_t circuit,
                   const Parameters& values,
                   std::vector<Device> devices);
    bool hasFrequencyControl() const { return parameters.frequencyControl; }
    count_t deviceCount() const { return static_cast<count_t>(deviceParameters.size()); }

    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& mode) override;
    void derivative(const IOdata& inputs,
                    const StateData& stateData,
                    double deriv[],
                    const SolverMode& mode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateData,
                         double update[],
                         const SolverMode& mode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& mode) override;

  private:
    enum Measurement : index_t { voltage, activePower, reactivePower, frequency, measurementCount };
    using Measurements = std::array<double, measurementCount>;
    enum Filter : index_t {
        reactiveMeasurement,
        reactivePI,
        reactiveLag,
        activeMeasurement,
        activePI,
        activeLag,
        filterCount
    };

    Parameters parameters;
    std::vector<Device> deviceParameters;
    index_t branchBus = kNullLocation;
    index_t branchCircuit = 1;
    Link* monitoredLink = nullptr;
    index_t monitoredTerminal = 0;
    double measurementScale = 1.0;
    double initialMeasuredVoltage = 1.0, initialMeasuredPower = 0.0, initialFrequency = 1.0;
    double voltageReferenceChange = 0.0, reactiveReferenceChange = 0.0, activeReferenceChange = 0.0;
    std::array<index_t, filterCount> filterLocations{};
    std::vector<index_t> deviceFilterLocations;
    index_t differentialCount = 0;

    index_t outputState(index_t outNum) const override;
    Measurements measurements(const StateData& stateData, const SolverMode& mode) const;
    double reactiveInput(const Measurements& values) const;
    void evaluate(const Measurements& values,
                  const double state[],
                  std::span<double> commands,
                  std::span<double> rates) const;
};

}  // namespace griddyn
