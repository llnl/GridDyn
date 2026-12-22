/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "Sensor.h"
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn {
class GridBus;
class Link;

/** Continuous bus measurement whose states belong to the containing area. */
class BusMeasurementSensor: public Sensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a named bus measurement sensor.
    explicit BusMeasurementSensor(const std::string& name);
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    double getOutput(const IOdata& inputs,
                     const StateData& stateData,
                     const SolverMode& sMode,
                     index_t outNum = 0) const override;
    double getOutput(index_t outNum = 0) const override;
    index_t getOutputLoc(const SolverMode& sMode, index_t outNum) const override;
    void outputPartialDerivatives(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const SolverMode& sMode) override;

    /// Return the bus supplying the measurements.
    GridBus* sourceBus() const { return bus(); }

  protected:
    /// Return the resolved measurement bus.
    GridBus* bus() const;
    /// Evaluate the bus angle from the solver state.
    double angle(const StateData& stateData, const SolverMode& sMode) const;
    /// Evaluate the bus voltage magnitude from the solver state.
    double voltage(const StateData& stateData, const SolverMode& sMode) const;
    /// Configure the number of algebraic and differential sensor states.
    void defineStates(count_t alg, count_t diff);
    /// Map an output index to the sensor state.
    virtual index_t outputState(index_t outNum) const = 0;
};

/** ANDES PLL1/PLL2 equations; each instance has an independent bus source and state. */
class PLLSensor: public BusMeasurementSensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a phase-locked loop sensor with optional voltage phase detection.
    explicit PLLSensor(const std::string& name = "PLL_#", bool voltagePhase = false);
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    using BusMeasurementSensor::set;
    void set(std::string_view param, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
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

  protected:
    /// Map the PLL output index to its local state.
    index_t outputState(index_t outNum) const override;
    /// Whether voltage phase detection is enabled.
    bool phaseDetector = false;
    double Kp = 0.1,  //!< PLL proportional gain.
        Ki = 0.1,  //!< PLL integral gain.
        Tf = 0.05,  //!< Bus angle filter time constant (seconds).
        Tp = 0.05,  //!< PLL internal angle filter time constant (seconds).
        fn = 60.0;  //!< Nominal frequency (Hz).
};

/// Phase-locked loop sensor with bus angle input.
class PLL1Sensor final: public PLLSensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a named PLL1 phase-locked loop sensor.
    explicit PLL1Sensor(const std::string& objName = "PLL1_#"): PLLSensor(objName, false) {}
    CoreObject* clone(CoreObject* obj = nullptr) const override;
};

/// Phase-locked loop sensor with voltage phase detection.
class PLL2Sensor final: public PLLSensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a named PLL2 phase-locked loop sensor.
    explicit PLL2Sensor(const std::string& objName = "PLL2_#"): PLLSensor(objName, true) {}
    CoreObject* clone(CoreObject* obj = nullptr) const override;
};

/** Bus-angle frequency deviation and ROCOF with the BUSROCOF filter equations. */
class BusROCOFSensor final: public BusMeasurementSensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a named rate-of-change-of-frequency sensor.
    explicit BusROCOFSensor(const std::string& name = "BUSROCOF_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    using BusMeasurementSensor::set;
    void set(std::string_view param, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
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

  protected:
    /// Map the ROCOF output index to its local state.
    index_t outputState(index_t outNum) const override;

  private:
    double Tf = 0.02, Tw = 0.1, Tr = 0.1, fn = 60.0;
    double initialAngle = 0.0, lastAngle = 0.0;
    double deviation(const double diff[]) const;
};

/** Algebraic network frequency divider on a closed electrical area. */
class FreqDivSensor final: public BusMeasurementSensor {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a named frequency divider sensor.
    explicit FreqDivSensor(const std::string& name = "FreqDiv_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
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

  protected:
    /// Map the frequency divider output index to its local state.
    index_t outputState(index_t outNum) const override;

  private:
    struct Neighbor {
        FreqDivSensor* sensor;
        Link* link;
        bool firstTerminal;
    };
    struct Machine {
        class DynamicGenerator* generator;
        double coefficient;
    };
    std::vector<Neighbor> neighbors;
    std::vector<Machine> machines;
    double diagonal = 0.0;
    static std::pair<double, double> lineCoefficients(const Neighbor& neighbor);
    double effectiveDiagonal() const;
    double frequencyResidual(const StateData& stateData,
                             const SolverMode& sMode,
                             double ownFrequency) const;
};

}  // namespace griddyn
