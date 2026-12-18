/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Link.h"
#include <array>
#include <string>
#include <string_view>

namespace griddyn::links {

/** Two-terminal LCC HVDC power flow with the internal DC equations eliminated locally. */
class LccDcLine final: public Link {
  public:
    /// Electrical data and tap or firing-angle limits for one LCC converter station.
    struct Converter {
        int bridges = 0;  //!< Number of converter bridges in series.
        double valveBaseKv = 0.0;  //!< Converter valve-side base AC voltage, in kV.
        double resistanceOhm = 0.0;  //!< Converter transformer resistance in ohms.
        double reactanceOhm = 0.0;  //!< Converter commutation reactance in ohms.
        double valveDropKv = 0.0;  //!< Valve forward-voltage drop in kV.
        double tap = 1.0;  //!< Operating transformer tap ratio.
        double minTap = 1.0;  //!< Minimum available transformer tap ratio.
        double maxTap = 1.0;  //!< Maximum available transformer tap ratio.
        double tapStep = 0.0;  //!< Discrete tap increment.
        double minAngleDeg = 0.0;  //!< Minimum firing or extinction angle in degrees.
        double nominalMaxAngleDeg = 90.0;  //!< Nominal upper firing or extinction angle in degrees.
    };

    /// Select blocked, rectifier power, inverter power, or current control.
    enum class Control { Blocked, RectifierPower, InverterPower, Current };
    /// DC line and converter data used to derive the power-flow operating point.
    struct Data {
        std::array<Converter, 2>
            converters;  //!< Rectifier and inverter converter data in terminal order.
        Control control = Control::Blocked;  //!< Requested DC power-flow control mode.
        double resistanceOhm = 0.0;  //!< Resistance of the DC transmission line in ohms.
        double order = 0.0;  //!< MW for power control, kA for current control
        double scheduledVoltageKv = 0.0;  //!< Scheduled DC voltage in kV.
        double compoundingOhm =
            0.0;  //!< Compounding resistance for the controlled voltage in ohms.
        double currentMargin = 0.0;  //!< Fractional current margin for converter voltage limiting.
        double switchVoltageKv = 0.0;  //!< Inverter voltage threshold for switching from power to
                                       //!< current control, in kV.
        /// Check whether the line settings and both converter records satisfy model requirements.
        bool valid() const;
    };

    /// Construct an LCC line with the supplied electrical and control data.
    explicit LccDcLine(const std::string& name, const Data& lineData);
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    std::string getString(std::string_view param) const override;
    /// Return the configured converter and DC transmission line data.
    const Data& getData() const { return data; }

    void updateLocalCache() override;
    void updateLocalCache(const IOdata& inputs,
                          const StateData& state,
                          const SolverMode& mode) override;
    using Link::getOutputs;
    IOdata getOutputs(id_type_t bus, const StateData& state, const SolverMode& mode) const override;
    void ioPartialDerivatives(id_type_t bus,
                              const StateData& state,
                              MatrixData<double>& matrix,
                              const IOlocs& inputLocs,
                              const SolverMode& mode) override;
    using Link::outputPartialDerivatives;
    void outputPartialDerivatives(id_type_t bus,
                                  const StateData& state,
                                  MatrixData<double>& matrix,
                                  const SolverMode& mode) override;
    count_t outputDependencyCount(index_t num, const SolverMode& mode) const override;

  private:
    enum class Status { Operating, Blocked, OutOfService, InvalidData, ZeroOrder, Infeasible };
    enum class VoltageLimit { Schedule, Rectifier, Inverter };
    struct OperatingPoint {
        double current = 0.0;  //!< kA
        std::array<double, 2> voltage{};  //!< kV
        std::array<double, 2> power{};  //!< MW drawn from the AC buses
        std::array<double, 2> reactive{};  //!< MVAr drawn from the AC buses
        std::array<double, 2> angle{};  //!< radians
        std::array<double, 2> tap{};
        Control control = Control::Blocked;
        Status status = Status::OutOfService;
        VoltageLimit voltageLimit = VoltageLimit::Schedule;
        double currentOrder = 0.0;  //!< kA after control-mode selection, before curtailment
        bool powerCeiling = false;
    };

    Data data;
    bool validData;
    OperatingPoint point;
    bool active() const;
    bool powerOrdered() const;
    double powerDiscriminant() const;
    double requestedCurrent() const;
    std::string limitingCondition() const;
    size_t terminal(id_type_t bus) const;
    OperatingPoint solve(const std::array<double, 2>& acVoltage) const;
    void storePoint();
    void voltageDerivative(size_t output,
                           size_t input,
                           index_t column,
                           MatrixData<double>& matrix,
                           const std::array<double, 2>& voltages) const;
};

}  // namespace griddyn::links
