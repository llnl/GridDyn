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
    /// Settings for shared plant measurements, control loops, and output limits.
    struct Parameters {
        double tfltr = 0.02;  //!< Reactive measurement filter time constant in seconds.
        double kp = 0.0;  //!< Proportional gain of the reactive control loop.
        double ki = 1.0;  //!< Integral gain of the reactive control loop.
        double tft = 0.0;  //!< Lead time constant of the reactive output compensator in seconds.
        double tfv = 0.05;  //!< Lag time constant of the reactive output compensator in seconds.
        bool voltageControl = true;  //!< Select voltage or reactive power regulation.
        double vfrz = 0.7;  //!< Per-unit voltage below which the reactive integrator freezes.
        double rc = 0.0;  //!< Resistance used for line-drop compensation.
        double xc = 0.0;  //!< Reactance used for line-drop compensation.
        double kc = 0.0;  //!< Reactive-power gain applied to voltage for droop compensation.
        bool lineDropCompensation = false;  //!< Enable line-drop compensation in voltage control.
        double emax = 0.1;  //!< Upper bound on the reactive control error.
        double emin = -0.1;  //!< Lower bound on the reactive control error.
        double dbd = 0.0;  //!< Symmetric deadband half-width for the reactive control error.
        double qmax = 1.0;  //!< Upper bound on the reactive controller command.
        double qmin = -1.0;  //!< Lower bound on the reactive controller command.
        double kpg = 0.0;  //!< Proportional gain of the active control loop.
        double kig = 1.0;  //!< Integral gain of the active control loop.
        double tp = 0.05;  //!< Active-power measurement filter time constant in seconds.
        double fdbd1 = 0.0;  //!< Lower edge of the frequency-error deadband.
        double fdbd2 = 0.0;  //!< Upper edge of the frequency-error deadband.
        double femax = 1.0;  //!< Upper bound on the active control error.
        double femin = -1.0;  //!< Lower bound on the active control error.
        double pmax = 1.0;  //!< Upper bound on the active controller command.
        double pmin = -1.0;  //!< Lower bound on the active controller command.
        double tlag = 0.05;  //!< Active controller output lag time constant in seconds.
        double ddn = 0.0;  //!< Droop gain applied to negative frequency error.
        double dup = 0.0;  //!< Droop gain applied to positive frequency error.
        bool frequencyControl = false;  //!< Enable the active-power loop with frequency feedback.
        double mvaBase = 0.0;  //!< Plant MVA base. Zero uses the system base.
    };

    /// Distribution settings for one device receiving the shared plant commands.
    struct Device {
        double kw = 1.0;  //!< Weight on the shared reactive or voltage command.
        double kz = 1.0;  //!< Weight on the shared active-power command.
        double tw = 0.0;  //!< Command filter time constant in seconds. Zero bypasses both filters.
    };

    /// Construct a plant controller with the given GridDyn object name.
    explicit REPCB(const std::string& name = "REPCB_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    using BusMeasurementSensor::set;
    void set(std::string_view field, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view field, units::unit unitType = units::defunit) const override;
    /// Configure the monitored branch and device distribution before dynamic initialization.
    /// @param regulatedBus Bus measured by the controller and one terminal of the monitored branch.
    /// @param otherBranchBus User ID of the other terminal of the monitored branch.
    /// @param circuit Circuit identifier used to select a branch between the two buses.
    /// @param values Shared controller parameters.
    /// @param devices Distribution settings in output pair order.
    void configure(GridBus& regulatedBus,
                   index_t otherBranchBus,
                   index_t circuit,
                   const Parameters& values,
                   std::vector<Device> devices);
    /// Return whether the plant's active-power loop uses frequency feedback.
    bool hasFrequencyControl() const { return parameters.frequencyControl; }
    /// Return the number of devices receiving controller commands.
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
