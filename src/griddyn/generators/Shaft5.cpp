/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "Shaft5.h"

#include "../ControlSignalRouting.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "gmlc/utilities/stringOps.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
Shaft5::Shaft5(const std::string& name): GridSubModel(name)
{
    m_inputSize = INPUT_COUNT;
}

const ModelDescription& Shaft5::getModelDescription() const
{
    static const auto description = ModelDescription::define<Shaft5>(
        "SHAFT5",
        &GridSubModel::getModelDescription(),
        {parameter({"mhp"}, &Shaft5::mHP, units::second, "HP inertia (2H)"),
         parameter({"mip"}, &Shaft5::mIP, units::second, "IP inertia (2H)"),
         parameter({"mlp"}, &Shaft5::mLP, units::second, "LP inertia (2H)"),
         parameter({"mex"}, &Shaft5::mEX, units::second, "Exciter inertia (2H)"),
         parameter({"khp"}, &Shaft5::kHP, units::one, "HP-IP stiffness"),
         parameter({"kip"}, &Shaft5::kIP, units::one, "IP-LP stiffness"),
         parameter({"klp"}, &Shaft5::kLP, units::one, "LP-rotor stiffness"),
         parameter({"kex"}, &Shaft5::kEX, units::one, "Rotor-exciter stiffness"),
         parameter({"dhp"}, &Shaft5::dHP, units::one, "HP damping"),
         parameter({"dip"}, &Shaft5::dIP, units::one, "IP damping"),
         parameter({"dlp"}, &Shaft5::dLP, units::one, "LP damping"),
         parameter({"dex"}, &Shaft5::dEX, units::one, "Exciter damping"),
         parameter({"d12"}, &Shaft5::d12, units::one, "HP-IP damping"),
         parameter({"d23"}, &Shaft5::d23, units::one, "IP-LP damping"),
         parameter({"d34"}, &Shaft5::d34, units::one, "LP-rotor damping"),
         parameter({"d45"}, &Shaft5::d45, units::one, "Rotor-exciter damping"),
         state({"hp_angle"}, units::rad, DHP, "HP angle"),
         state({"hp_speed", "whp"}, units::puHz, WHP, "HP speed"),
         state({"ip_angle"}, units::rad, DIP, "IP angle"),
         state({"ip_speed", "wip"}, units::puHz, WIP, "IP speed"),
         state({"lp_angle"}, units::rad, DLP, "LP angle"),
         state({"lp_speed", "wlp"}, units::puHz, WLP, "LP speed"),
         state({"ex_angle"}, units::rad, DEX, "Exciter angle"),
         state({"ex_speed", "wex"}, units::puHz, WEX, "Exciter speed")});
    return description;
}

CoreObject* Shaft5::clone(CoreObject* obj) const
{
    auto* copy = cloneBase<Shaft5, GridSubModel>(this, obj);
    if (copy != nullptr) {
        copy->mHP = mHP;
        copy->mIP = mIP;
        copy->mLP = mLP;
        copy->mEX = mEX;
        copy->kHP = kHP;
        copy->kIP = kIP;
        copy->kLP = kLP;
        copy->kEX = kEX;
        copy->dHP = dHP;
        copy->dIP = dIP;
        copy->dLP = dLP;
        copy->dEX = dEX;
        copy->d12 = d12;
        copy->d23 = d23;
        copy->d34 = d34;
        copy->d45 = d45;
        copy->m_output = m_output;
    }
    return copy;
}

void Shaft5::set(std::string_view param, double value, units::unit unitType)
{
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (!isSetHandled(getModelDescription().trySet(*this, key, value, unitType))) {
        GridSubModel::set(param, value, unitType);
    }
}

double Shaft5::get(std::string_view param, units::unit unitType) const
{
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (const auto value = getModelDescription().tryGet(*this, key, unitType)) {
        return *value;
    }
    return GridSubModel::get(key, unitType);
}

std::array<Shaft5::Section, 4> Shaft5::sections() const
{
    return {{{.left = DHP, .right = DIP, .stiffness = kHP, .damping = d12},
             {.left = DIP, .right = DLP, .stiffness = kIP, .damping = d23},
             {.left = DLP, .right = ROTOR, .stiffness = kLP, .damping = d34},
             {.left = ROTOR, .right = DEX, .stiffness = kEX, .damping = d45}}};
}

void Shaft5::dynObjectInitializeA(CoreTime /*time*/, std::uint32_t /*flags*/)
{
    for (const auto parameter : {mHP, mIP, mLP, mEX, kHP, kIP, kLP, kEX}) {
        if (!std::isfinite(parameter) || parameter <= 0.0) {
            throw InvalidParameterValue(
                "SHAFT5 inertias and stiffnesses must be finite and positive");
        }
    }
    for (const auto damping : {dHP, dIP, dLP, dEX, d12, d23, d34, d45}) {
        if (!std::isfinite(damping)) {
            throw InvalidParameterValue("SHAFT5 damping must be finite");
        }
    }
    auto& local = offsets.local().local;
    local.diffSize = STATE_COUNT;
    // 29 entries for the shaft equations and up to five extra rotor-row columns.
    local.jacSize = 34;
}

void Shaft5::dynObjectInitializeB(const IOdata& inputs,
                                  const IOdata& /*desiredOutput*/,
                                  IOdata& fieldSet)
{
    if (inputs.size() < INPUT_COUNT ||
        !std::all_of(inputs.begin(), inputs.begin() + INPUT_COUNT, [](double value) {
            return std::isfinite(value) && value != kNullVal;
        })) {
        throw InvalidParameterValue(
            "SHAFT5 requires initial rotor angle, speed, and turbine torque");
    }
    const double angle = inputs[ROTOR_ANGLE];
    const double torque = inputs[TURBINE_TORQUE];
    m_state[DLP] = angle + (torque / kLP);
    m_state[DIP] = m_state[DLP] + (torque / kIP);
    m_state[DHP] = m_state[DIP] + (torque / kHP);
    m_state[DEX] = angle;
    for (const auto speed : {WHP, WIP, WLP, WEX}) {
        m_state[speed] = inputs[ROTOR_SPEED];
    }
    m_output = torque;
    fieldSet = {torque};
}

std::array<double, Shaft5::STATE_COUNT> Shaft5::rates(const IOdata& inputs,
                                                      const double state[]) const
{
    std::array<double, STATE_COUNT> rate{};
    const std::array angles{DHP, DIP, DLP, DEX};
    const std::array selfDamping{dHP, dIP, dLP, dEX};
    const std::array mass{mHP, mIP, mLP, mEX};
    for (std::size_t index = 0; index < angles.size(); ++index) {
        const auto angle = angles[index];
        const double deviation = state[angle + 1] - 1.0;
        rate[angle] = systemBaseFrequency * deviation;
        rate[angle + 1] = -selfDamping[index] * deviation;
    }
    rate[WHP] += inputs[TURBINE_TORQUE];
    for (const auto& [left, right, stiffness, damping] : sections()) {
        const double leftAngle = (left == ROTOR) ? inputs[ROTOR_ANGLE] : state[left];
        const double rightAngle = (right == ROTOR) ? inputs[ROTOR_ANGLE] : state[right];
        const double leftSpeed = (left == ROTOR) ? inputs[ROTOR_SPEED] : state[left + 1];
        const double rightSpeed = (right == ROTOR) ? inputs[ROTOR_SPEED] : state[right + 1];
        const double torque =
            (stiffness * (leftAngle - rightAngle)) + (damping * (leftSpeed - rightSpeed));
        if (left != ROTOR) {
            rate[left + 1] -= torque;
        }
        if (right != ROTOR) {
            rate[right + 1] += torque;
        }
    }
    for (std::size_t index = 0; index < angles.size(); ++index) {
        rate[angles[index] + 1] /= mass[index];
    }
    return rate;
}

void Shaft5::derivative(const IOdata& inputs,
                        const StateData& data,
                        double deriv[],
                        const SolverMode& mode)
{
    if (hasDifferential(mode)) {
        const auto loc = offsets.getLocations(data, deriv, mode, this);
        const auto rate = rates(inputs, loc.diffStateLoc);
        std::copy(rate.begin(), rate.end(), loc.destDiffLoc);
    }
}

void Shaft5::residual(const IOdata& inputs,
                      const StateData& data,
                      double resid[],
                      const SolverMode& mode)
{
    if (hasDifferential(mode)) {
        const auto loc = offsets.getLocations(data, resid, mode, this);
        const auto rate = rates(inputs, loc.diffStateLoc);
        for (index_t index = 0; index < STATE_COUNT; ++index) {
            loc.destDiffLoc[index] = rate[index] - loc.dstateLoc[index];
        }
    }
}

void Shaft5::jacobianElements(const IOdata& /*inputs*/,
                              const StateData& data,
                              MatrixData<double>& matrix,
                              const IOlocs& inputLocs,
                              const SolverMode& mode)
{
    if (!hasDifferential(mode)) {
        return;
    }
    const auto offset = offsets.getDiffOffset(mode);
    const auto assign = [&matrix](index_t row, index_t col, double value) {
        if (col != kNullLocation && value != 0.0) {
            matrix.assign(row, col, value);
        }
    };
    const std::array angles{DHP, DIP, DLP, DEX};
    const std::array selfDamping{dHP, dIP, dLP, dEX};
    const std::array mass{mHP, mIP, mLP, mEX};
    for (std::size_t index = 0; index < angles.size(); ++index) {
        const auto angle = offset + angles[index];
        assign(angle, angle, -data.cj);
        assign(angle, angle + 1, systemBaseFrequency);
        assign(angle + 1, angle + 1, (-selfDamping[index] / mass[index]) - data.cj);
    }
    assign(offset + WHP, inputLocs[TURBINE_TORQUE], 1.0 / mHP);

    const auto column = [offset, &inputLocs](index_t node, index_t shift) {
        return (node == ROTOR) ? inputLocs[shift] : offset + node + shift;
    };
    const auto addSection = [&](index_t node, index_t other, const Section& section) {
        if (node != ROTOR) {
            const double invMass = 1.0 / mass[static_cast<std::size_t>(node / 2)];
            const auto row = offset + node + 1;
            assign(row, column(node, 0), -section.stiffness * invMass);
            assign(row, column(other, 0), section.stiffness * invMass);
            assign(row, column(node, 1), -section.damping * invMass);
            assign(row, column(other, 1), section.damping * invMass);
        }
    };
    for (const auto& section : sections()) {
        addSection(section.left, section.right, section);
        addSection(section.right, section.left, section);
    }
}

double Shaft5::getOutput(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         index_t output) const
{
    if (output != 0) {
        return kNullVal;
    }
    if (inputs.empty()) {
        return m_output;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const auto* state = loc.diffStateLoc;
    return (kLP * (state[DLP] - inputs[ROTOR_ANGLE])) + (kEX * (state[DEX] - inputs[ROTOR_ANGLE])) +
        (d34 * (state[WLP] - inputs[ROTOR_SPEED])) + (d45 * (state[WEX] - inputs[ROTOR_SPEED]));
}

void Shaft5::appendTorqueDerivatives(const SolverMode& mode,
                                     index_t rotorAngleLoc,
                                     index_t rotorSpeedLoc,
                                     std::vector<ControlSignalDerivative>& terms) const
{
    if (hasDifferential(mode) && !isLocal(mode)) {
        const auto offset = offsets.getDiffOffset(mode);
        for (const auto& term :
             {ControlSignalDerivative{.location = offset + DLP, .value = kLP},
              ControlSignalDerivative{.location = offset + WLP, .value = d34},
              ControlSignalDerivative{.location = offset + DEX, .value = kEX},
              ControlSignalDerivative{.location = offset + WEX, .value = d45},
              ControlSignalDerivative{.location = rotorAngleLoc, .value = -(kLP + kEX)},
              ControlSignalDerivative{.location = rotorSpeedLoc, .value = -(d34 + d45)}}) {
            if (term.location != kNullLocation && term.value != 0.0) {
                terms.push_back(term);
            }
        }
    }
}

void Shaft5::updateLocalCache(const IOdata& inputs, const StateData& data, const SolverMode& mode)
{
    m_output = getOutput(inputs, data, mode);
}

void Shaft5::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*mode*/)
{
    const double timeStep = time - prevTime;
    const auto rate = rates(inputs, m_state.data());
    for (index_t index = 0; index < STATE_COUNT; ++index) {
        m_state[index] += timeStep * rate[index];
    }
    prevTime = time;
    m_output = getOutput(inputs, emptyStateData, cLocalSolverMode);
}

const std::vector<stringVec>& Shaft5::outputNames() const
{
    static const std::vector<stringVec> names{{"rotor_torque", "torque"}};
    return names;
}
}  // namespace griddyn
