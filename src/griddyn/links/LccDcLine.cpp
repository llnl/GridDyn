/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "LccDcLine.h"

#include "../GridBus.h"
#include "core/ModelParameter.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <tuple>
#include <utility>

namespace griddyn::links {
namespace {
    constexpr double bridgeVoltage = 3.0 * std::numbers::sqrt2 / kPI;
    constexpr double radians = kPI / 180.0;

    struct Bridge {
        const LccDcLine::Converter& mSettings;
        double mEmf;  //!< ideal bridge-group voltage at unity tap (kV)
        double mCommutationDrop;  //!< voltage drop per kA from commutation overlap
        double mLossSlope;  //!< resistive voltage drop per kA
        double mLossOffset;  //!< valve drop (kV)

        Bridge(const LccDcLine::Converter& converter, double acVoltage):
            mSettings(converter),
            mEmf(bridgeVoltage * converter.bridges * converter.valveBaseKv * acVoltage),
            mCommutationDrop(3.0 / kPI * converter.bridges * converter.reactanceOhm),
            mLossSlope(2.0 * converter.bridges * converter.resistanceOhm),
            mLossOffset(converter.bridges * converter.valveDropKv)
        {
        }

        [[nodiscard]] double maxNoLoadVoltage() const
        {
            return mEmf * std::cos(mSettings.minAngleDeg * radians) / mSettings.minTap;
        }

        [[nodiscard]] double tapForVoltage(double voltage) const
        {
            // Choose the highest tap that can supply the voltage at the minimum angle.
            // Tap steps are measured from the imported tap position.
            const auto feasibleTap = mEmf * std::cos(mSettings.minAngleDeg * radians) / voltage;
            if (feasibleTap >= mSettings.maxTap) {
                return mSettings.maxTap;
            }
            if (mSettings.tapStep > 0.0) {
                const auto steps = std::floor((feasibleTap - mSettings.tap) / mSettings.tapStep);
                return std::max(mSettings.minTap, mSettings.tap + (steps * mSettings.tapStep));
            }
            return std::max(mSettings.minTap, feasibleTap);
        }

        [[nodiscard]] double reactiveFactor(double angle, double tap, double current) const
        {
            const auto cosine = std::cos(angle);
            const auto valveAc = mEmf / (bridgeVoltage * mSettings.bridges * tap);
            const auto cosineDrop =
                std::numbers::sqrt2 * mSettings.reactanceOhm * current / valveAc;
            const auto endCosine = cosine - cosineDrop;
            if (endCosine <= -1.0) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            const auto endAngle = std::acos(std::min(endCosine, 1.0));
            const auto overlap = endAngle - angle;
            if (overlap < 1e-7) {
                return std::tan(angle);
            }
            const auto sum = endAngle + angle;
            if (sum >= kPI) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            // Stable form of the fundamental-frequency overlap integral.
            return ((overlap / std::sin(overlap)) - std::cos(sum)) / std::sin(sum);
        }
    };
}  // namespace

bool LccDcLine::Data::valid() const
{
    return std::isfinite(resistanceOhm) && resistanceOhm >= 0.0 && std::isfinite(order) &&
        order >= 0.0 && std::isfinite(scheduledVoltageKv) &&
        (control == Control::Blocked || scheduledVoltageKv > 0.0) &&
        std::isfinite(compoundingOhm) && compoundingOhm >= 0.0 && compoundingOhm <= resistanceOhm &&
        std::isfinite(currentMargin) && currentMargin >= 0.0 && currentMargin <= 1.0 &&
        std::isfinite(switchVoltageKv) && switchVoltageKv >= 0.0 &&
        std::ranges::all_of(converters, [](const Converter& converter) {
               return converter.bridges > 0 && std::isfinite(converter.valveBaseKv) &&
                   converter.valveBaseKv > 0.0 && std::isfinite(converter.resistanceOhm) &&
                   converter.resistanceOhm >= 0.0 && std::isfinite(converter.reactanceOhm) &&
                   converter.reactanceOhm >= 0.0 && std::isfinite(converter.valveDropKv) &&
                   converter.valveDropKv >= 0.0 && std::isfinite(converter.tap) &&
                   converter.tap > 0.0 && std::isfinite(converter.minTap) &&
                   converter.minTap > 0.0 && std::isfinite(converter.maxTap) &&
                   converter.maxTap >= converter.minTap && std::isfinite(converter.tapStep) &&
                   converter.tapStep >= 0.0 && std::isfinite(converter.minAngleDeg) &&
                   converter.minAngleDeg >= 0.0 && converter.minAngleDeg < 90.0 &&
                   std::isfinite(converter.nominalMaxAngleDeg);
           });
}

LccDcLine::LccDcLine(const std::string& name, const Data& lineData):
    Link(name), data(lineData), validData(data.valid())
{
}

const ModelDescription& LccDcLine::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<LccDcLine>("LccDcLine", &Link::getModelDescription(), {});
    return description;
}

CoreObject* LccDcLine::clone(CoreObject* obj) const
{
    if (obj == nullptr) {
        obj = new LccDcLine(getName(), data);
    }
    auto* link = dynamic_cast<LccDcLine*>(obj);
    if (link != nullptr) {
        Link::clone(link);
        link->data = data;
        link->validData = validData;
        link->point = point;
    }
    return obj;
}

bool LccDcLine::active() const
{
    return validData && isEnabled() && isConnected() && B1 != nullptr && B2 != nullptr &&
        data.control != Control::Blocked && data.order > 0.0;
}

bool LccDcLine::powerOrdered() const
{
    return data.control == Control::RectifierPower || data.control == Control::InverterPower;
}

double LccDcLine::powerDiscriminant() const
{
    const auto resistance =
        (data.control == Control::RectifierPower ? data.resistanceOhm : 0.0) - data.compoundingOhm;
    return (data.scheduledVoltageKv * data.scheduledVoltageKv) + (4.0 * resistance * data.order);
}

double LccDcLine::requestedCurrent() const
{
    if (data.control == Control::Current) {
        return data.order;
    }
    if (!powerOrdered() || data.scheduledVoltageKv <= 0.0) {
        return 0.0;
    }
    const auto discriminant = powerDiscriminant();
    if (discriminant < 0.0) {
        // An inverter MW order beyond the nose has no root on the voltage schedule.
        // Use the current at maximum transferable power on that characteristic.
        return data.scheduledVoltageKv / (2.0 * data.compoundingOhm);
    }
    return (2.0 * data.order) / (data.scheduledVoltageKv + std::sqrt(discriminant));
}

size_t LccDcLine::terminal(id_type_t bus) const
{
    return (bus == 2 || isSameObject(bus, B2)) ? 1 : 0;
}

LccDcLine::OperatingPoint LccDcLine::solve(const std::array<double, 2>& acVoltage) const
{
    OperatingPoint result;
    result.status = Status::Infeasible;
    if (std::min(acVoltage[0], acVoltage[1]) <= 0.0) {
        return result;
    }
    const Bridge rectifier(data.converters[0], acVoltage[0]);
    const Bridge inverter(data.converters[1], acVoltage[1]);
    // Each converter bounds inverter voltage from above. Include the line drop on the
    // rectifier side. Converter resistance and valve drop are dissipative on both sides.
    const auto rectIntercept = rectifier.maxNoLoadVoltage() - rectifier.mLossOffset;
    const auto invIntercept = inverter.maxNoLoadVoltage() + inverter.mLossOffset;
    const auto rectSlope = rectifier.mCommutationDrop + rectifier.mLossSlope + data.resistanceOhm;
    const auto invSlope = inverter.mCommutationDrop - inverter.mLossSlope;
    const auto voltage = data.scheduledVoltageKv;
    const auto maxCurrentAtSchedule = [&](double intercept, double slope) {
        const auto netSlope = slope - data.compoundingOhm;
        return netSlope > 0.0 ? (intercept - voltage) / netSlope :
                                std::numeric_limits<double>::infinity();
    };
    const auto operatingCurrent = [&](double current) {
        const auto holdVoltage = std::min(maxCurrentAtSchedule(rectIntercept, rectSlope),
                                          maxCurrentAtSchedule(invIntercept, invSlope));
        return std::clamp(holdVoltage, current * (1.0 - data.currentMargin), current);
    };
    const auto selectVoltage = [&](double current) {
        const auto schedule = voltage - (data.compoundingOhm * current);
        const auto rectifierLimit = rectIntercept - (rectSlope * current);
        const auto inverterLimit = invIntercept - (invSlope * current);
        if (schedule <= std::min(rectifierLimit, inverterLimit) + 1e-9) {
            return std::pair{std::min({schedule, rectifierLimit, inverterLimit}),
                             VoltageLimit::Schedule};
        }
        if (rectifierLimit <= inverterLimit) {
            return std::pair{rectifierLimit, VoltageLimit::Rectifier};
        }
        return std::pair{inverterLimit, VoltageLimit::Inverter};
    };
    auto control = data.control;
    auto currentOrder = requestedCurrent();
    auto current = operatingCurrent(currentOrder);
    auto [inverterVoltage, voltageLimit] = selectVoltage(current);
    if (powerOrdered() && data.switchVoltageKv > 0.0 && inverterVoltage < data.switchVoltageKv) {
        control = Control::Current;
        currentOrder = data.order / voltage;
        current = operatingCurrent(currentOrder);
        std::tie(inverterVoltage, voltageLimit) = selectVoltage(current);
    }
    result.currentOrder = currentOrder;
    if (current <= 0.0 || inverterVoltage <= 0.0) {
        return result;
    }

    auto solved = result;
    solved.current = current;
    solved.voltage = {inverterVoltage + (data.resistanceOhm * current), inverterVoltage};
    const std::array<Bridge, 2> bridges{rectifier, inverter};
    for (size_t index = 0; index < bridges.size(); ++index) {
        const auto& bridge = bridges[index];
        const auto direction = index == 0 ? 1.0 : -1.0;
        const auto lossDrop = (bridge.mLossSlope * current) + bridge.mLossOffset;
        const auto idealVoltage =
            solved.voltage[index] + (bridge.mCommutationDrop * current) + (direction * lossDrop);
        if (idealVoltage <= 0.0) {
            return result;
        }
        const auto tap = bridge.tapForVoltage(idealVoltage);
        const auto angle = std::acos(std::clamp(idealVoltage * tap / bridge.mEmf, 0.0, 1.0));
        solved.tap[index] = tap;
        solved.angle[index] = angle;
        solved.power[index] = ((direction * solved.voltage[index]) + lossDrop) * current;
        solved.reactive[index] =
            std::abs(solved.power[index]) * bridge.reactiveFactor(angle, tap, current);
        if (!std::isfinite(solved.reactive[index]) || !std::isfinite(solved.power[index])) {
            return result;
        }
    }
    solved.control = control;
    solved.status = Status::Operating;
    solved.voltageLimit = voltageLimit;
    solved.powerCeiling =
        powerOrdered() && control != Control::Current && powerDiscriminant() < 0.0;
    return solved;
}

double LccDcLine::get(std::string_view param, units::unit unitType) const
{
    const auto convert = [unitType](double value, units::unit baseUnit) {
        return (unitType == units::defunit) ? value : units::convert(value, baseUnit, unitType);
    };
    if (param == "dc_current") {
        return convert(point.current * 1000.0, units::A);
    }
    if (param == "dc_requested_mw") {
        return convert(powerOrdered() ? data.order : 0.0, units::MW);
    }
    if (param == "dc_achieved_mw") {
        const auto orderedEnd = data.control == Control::InverterPower ? 1U : 0U;
        return convert(point.voltage[orderedEnd] * point.current, units::MW);
    }
    if (param == "dc_requested_current") {
        return convert(requestedCurrent() * 1000.0, units::A);
    }
    if (param == "dc_current_order") {
        return convert(point.currentOrder * 1000.0, units::A);
    }
    if (param == "dc_requested_voltage") {
        return convert(data.scheduledVoltageKv, units::kV);
    }
    if (param == "dc_achieved_voltage") {
        const auto voltage = point.status == Status::Operating ?
            point.voltage[1] + (data.compoundingOhm * point.current) :
            0.0;
        return convert(voltage, units::kV);
    }
    if (param == "rectifier_dc_voltage") {
        return convert(point.voltage[0], units::kV);
    }
    if (param == "inverter_dc_voltage") {
        return convert(point.voltage[1], units::kV);
    }
    if (param == "dc_line_loss") {
        return convert(data.resistanceOhm * point.current * point.current, units::MW);
    }
    if (param == "rectifier_mw") {
        return convert(point.power[0], units::MW);
    }
    if (param == "inverter_mw") {
        return convert(-point.power[1], units::MW);
    }
    if (param == "rectifier_mvar") {
        return convert(point.reactive[0], units::MVAR);
    }
    if (param == "inverter_mvar") {
        return convert(point.reactive[1], units::MVAR);
    }
    if (param == "alpha") {
        return convert(point.angle[0] / radians, units::deg);
    }
    if (param == "gamma") {
        return convert(point.angle[1] / radians, units::deg);
    }
    if (param == "rectifier_tap") {
        return point.tap[0];
    }
    if (param == "inverter_tap") {
        return point.tap[1];
    }
    return Link::get(param, unitType);
}

std::string LccDcLine::limitingCondition() const
{
    switch (point.status) {
        case Status::OutOfService:
            return "out_of_service";
        case Status::Blocked:
            return "blocked";
        case Status::InvalidData:
            return "invalid_data";
        case Status::Infeasible:
            return "infeasible";
        case Status::ZeroOrder:
            return "zero_order";
        case Status::Operating:
            break;
    }
    std::string limits;
    const auto append = [&limits](std::string_view limit) {
        if (!limits.empty()) {
            limits += ", ";
        }
        limits += limit;
    };
    if (point.voltageLimit == VoltageLimit::Rectifier) {
        append("rectifier_voltage");
    } else if (point.voltageLimit == VoltageLimit::Inverter) {
        append("inverter_voltage");
    }
    if (point.current < point.currentOrder - 1e-9) {
        append("current_reduced");
    }
    if (point.control == Control::Current && powerOrdered()) {
        append("low_voltage_switch");
    }
    if (point.powerCeiling) {
        append("power_ceiling");
    }
    for (size_t index = 0; index < data.converters.size(); ++index) {
        const auto& settings = data.converters[index];
        const auto angle = point.angle[index] / radians;
        if (point.tap[index] <= settings.minTap + 1e-9) {
            append(index == 0 ? "rectifier_min_tap" : "inverter_min_tap");
        }
        if (point.tap[index] >= settings.maxTap - 1e-9) {
            append(index == 0 ? "rectifier_max_tap" : "inverter_max_tap");
        }
        if (angle <= settings.minAngleDeg + 1e-7) {
            append(index == 0 ? "rectifier_min_angle" : "inverter_min_angle");
        }
        if (angle > settings.nominalMaxAngleDeg + 1e-7) {
            append(index == 0 ? "rectifier_above_nominal_angle" : "inverter_above_nominal_angle");
        }
    }
    return limits.empty() ? "none" : limits;
}

std::string LccDcLine::getString(std::string_view param) const
{
    if (param == "dc_limiting_condition") {
        return limitingCondition();
    }
    if (param == "dc_control_mode" || param == "dc_requested_mode") {
        switch (param == "dc_control_mode" ? point.control : data.control) {
            case Control::Blocked:
                return "blocked";
            case Control::RectifierPower:
                return "rectifier_power";
            case Control::InverterPower:
                return "inverter_power";
            case Control::Current:
                return "current";
        }
    }
    return Link::getString(param);
}

void LccDcLine::storePoint()
{
    if (active()) {
        point = solve({linkInfo.v1, linkInfo.v2});
    } else {
        point = {};
        if (!validData) {
            point.status = Status::InvalidData;
        } else if (data.control == Control::Blocked) {
            point.status = Status::Blocked;
        } else if (isEnabled() && isConnected() && B1 != nullptr && B2 != nullptr) {
            point.status = Status::ZeroOrder;
        }
    }
    linkFlows.P1 = point.power[0] / systemBasePower;
    linkFlows.P2 = point.power[1] / systemBasePower;
    linkFlows.Q1 = point.reactive[0] / systemBasePower;
    linkFlows.Q2 = point.reactive[1] / systemBasePower;
}

void LccDcLine::updateLocalCache()
{
    if (active()) {
        Link::updateLocalCache();
    }
    linkInfo.seqID = 0;
    storePoint();
}

void LccDcLine::updateLocalCache(const IOdata& /*inputs*/,
                                 const StateData& state,
                                 const SolverMode& mode)
{
    if (state.updateRequired(linkInfo.seqID)) {
        if (active()) {
            Link::updateLocalCache(noInputs, state, mode);
        }
        storePoint();
    }
}

IOdata LccDcLine::getOutputs(id_type_t bus, const StateData& state, const SolverMode& mode) const
{
    if (!active()) {
        return {0.0, 0.0};
    }
    const_cast<LccDcLine*>(this)->updateLocalCache(noInputs, state, mode);
    const auto index = terminal(bus);
    return {point.power[index] / systemBasePower, point.reactive[index] / systemBasePower};
}

void LccDcLine::voltageDerivative(size_t output,
                                  size_t input,
                                  index_t column,
                                  MatrixData<double>& matrix,
                                  const std::array<double, 2>& voltages) const
{
    if (column == kNullLocation || !active()) {
        return;
    }
    // The local solve changes branches at tap and operating limits. Differentiate
    // the same terminal equations used for the residual, including the active limits.
    constexpr double step = 1e-6;
    auto perturbed = voltages;
    perturbed[input] += step;
    const auto upper = solve(perturbed);
    perturbed[input] -= 2.0 * step;
    const auto lower = solve(perturbed);
    const auto scale = 1.0 / (2.0 * step * systemBasePower);
    matrix.assign(POUT_LOCATION, column, (upper.power[output] - lower.power[output]) * scale);
    matrix.assign(QOUT_LOCATION, column, (upper.reactive[output] - lower.reactive[output]) * scale);
}

void LccDcLine::ioPartialDerivatives(id_type_t bus,
                                     const StateData& state,
                                     MatrixData<double>& matrix,
                                     const IOlocs& inputLocs,
                                     const SolverMode& mode)
{
    updateLocalCache(noInputs, state, mode);
    const auto index = terminal(bus);
    voltageDerivative(
        index, index, inputLocs[VOLTAGE_IN_LOCATION], matrix, {linkInfo.v1, linkInfo.v2});
}

void LccDcLine::outputPartialDerivatives(id_type_t bus,
                                         const StateData& state,
                                         MatrixData<double>& matrix,
                                         const SolverMode& mode)
{
    if (!active()) {
        return;
    }
    updateLocalCache(noInputs, state, mode);
    const auto index = terminal(bus);
    const auto* other = index == 0 ? B2 : B1;
    voltageDerivative(index,
                      1 - index,
                      other->getOutputLoc(mode, VOLTAGE_IN_LOCATION),
                      matrix,
                      {linkInfo.v1, linkInfo.v2});
}

count_t LccDcLine::outputDependencyCount(index_t /*num*/, const SolverMode& /*mode*/) const
{
    return active() ? 1 : 0;
}

}  // namespace griddyn::links
