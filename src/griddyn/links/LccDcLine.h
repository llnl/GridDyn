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
    struct Converter {
        int bridges = 0;
        double valveBaseKv = 0.0;
        double resistanceOhm = 0.0;
        double reactanceOhm = 0.0;
        double valveDropKv = 0.0;
        double tap = 1.0;
        double minTap = 1.0;
        double maxTap = 1.0;
        double tapStep = 0.0;
        double minAngleDeg = 0.0;
        double nominalMaxAngleDeg = 90.0;
    };

    enum class Control { Blocked, RectifierPower, InverterPower, Current };
    struct Data {
        std::array<Converter, 2> converters;
        Control control = Control::Blocked;
        double resistanceOhm = 0.0;
        double order = 0.0;  //!< MW for power control, kA for current control
        double scheduledVoltageKv = 0.0;
        double compoundingOhm = 0.0;
        double currentMargin = 0.0;
        double switchVoltageKv = 0.0;
        bool valid() const;
    };

    explicit LccDcLine(const std::string& name, const Data& lineData);
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    std::string getString(std::string_view param) const override;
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
