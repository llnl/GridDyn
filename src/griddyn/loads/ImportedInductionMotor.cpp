/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "ImportedInductionMotor.h"

#include "../GridBus.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace griddyn::loads {

ImportedInductionMotor::ImportedInductionMotor(Kind kind, const std::string& name):
    MotorLoad3(name), mKind(kind)
{
    opFlags.set(USES_BUS_FREQUENCY);
    H = 1.0;
    if (kind != Kind::MOTOR1) {
        mSubtransientTime = 0.025;
    }
}
const ModelDescription& ImportedInductionMotor::getModelDescription() const
{
    static const auto description = ModelDescription::define<ImportedInductionMotor>(
        "ImportedInductionMotor",
        &MotorLoad3::getModelDescription(),
        {parameter({"ls", "x0"},
                   &ImportedInductionMotor::mSynchronous,
                   units::one,
                   "Synchronous reactance"),
         parameter(
             {"lp", "xp"}, &ImportedInductionMotor::mTransient, units::one, "Transient reactance"),
         parameter({"xpp", "lpp"},
                   &ImportedInductionMotor::mSubtransient,
                   units::one,
                   "Subtransient reactance"),
         parameter({"tp", "tpo"},
                   &ImportedInductionMotor::mTransientTime,
                   units::second,
                   "Transient rotor time constant"),
         parameter({"tpp", "tppo"},
                   &ImportedInductionMotor::mSubtransientTime,
                   units::second,
                   "Subtransient rotor time constant"),
         parameter({"xl", "ll"},
                   &ImportedInductionMotor::mLeakage,
                   units::one,
                   "Stator leakage reactance"),
         parameter({"ra", "rs"}, &ImportedInductionMotor::r, units::one, "Stator resistance"),
         parameter(
             {"xa"}, &ImportedInductionMotor::x, units::one, "CIM5BL stator leakage reactance"),
         parameter({"e1"}, &ImportedInductionMotor::mE1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ImportedInductionMotor::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ImportedInductionMotor::mE2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ImportedInductionMotor::mSe2, units::one, "Second saturation factor"),
         parameter({"d"},
                   &ImportedInductionMotor::mTorqueExponent,
                   units::one,
                   "Shaft-load speed exponent"),
         parameter({"tnom"},
                   &ImportedInductionMotor::mStartingTorque,
                   units::one,
                   "Specified starting torque"),
         parameter({"vt"},
                   &ImportedInductionMotor::mVoltageLimit,
                   units::puV,
                   "Undervoltage trip threshold"),
         parameter({"tv"},
                   &ImportedInductionMotor::mVoltageDelay,
                   units::second,
                   "Undervoltage pickup delay"),
         parameter({"ft"},
                   &ImportedInductionMotor::mFrequencyLimit,
                   units::Hz,
                   "Frequency deviation trip threshold"),
         parameter({"tf"},
                   &ImportedInductionMotor::mFrequencyDelay,
                   units::second,
                   "Frequency pickup delay"),
         parameter({"pmult"}, &ImportedInductionMotor::mPmult, units::one, "Motor base multiplier"),
         parameter({"vi"}, &ImportedInductionMotor::mVi, units::puV, "CIM5BL drop voltage"),
         parameter(
             {"ti"}, &ImportedInductionMotor::mTi, units::one, "CIM5BL pickup delay in cycles"),
         parameter(
             {"tb"}, &ImportedInductionMotor::mTb, units::one, "CIM5BL breaker delay in cycles"),
         parameter({"r2"}, &ImportedInductionMotor::mR2, units::one, "Second rotor resistance"),
         parameter({"x2"}, &ImportedInductionMotor::mX2, units::one, "Second rotor reactance"),
         parameter(
             {"mtype", "it"}, &ImportedInductionMotor::mMotorType, units::one, "CIM circuit type"),
         flag({"tripped"}, &ImportedInductionMotor::mTripped, "Latched motor disconnection"),
         flag({"starting"},
              &ImportedInductionMotor::mStarting,
              "Initialize the motor at standstill"),
         state<ImportedInductionMotor>({"ekr"},
                                       units::one,
                                       [](const auto& motor) {
                                           return motor.rotorStates() == 5 ? 5 : kInvalidLocation;
                                       }),
         state<ImportedInductionMotor>({"eki"},
                                       units::one,
                                       [](const auto& motor) {
                                           return motor.rotorStates() == 5 ? 6 : kInvalidLocation;
                                       }),
         state<ImportedInductionMotor>({"voltage_timer"},
                                       units::second,
                                       [](const auto& motor) { return motor.rotorStates() + 2; }),
         state<ImportedInductionMotor>({"frequency_timer"}, units::second, [](const auto& motor) {
             return motor.rotorStates() + 3;
         })});
    return description;
}
CoreObject* ImportedInductionMotor::clone(CoreObject* object) const
{
    if (object == nullptr) {
        if (mKind == Kind::MOTOR1) {
            object = new MotorLoadMOTOR1();
        } else if (mKind == Kind::CIMTR2) {
            object = new MotorLoadCIMTR2();
        } else {
            object = new MotorLoadCIM5BL();
        }
    }
    auto* copied = dynamic_cast<ImportedInductionMotor*>(object);
    if (copied == nullptr) {
        return object;
    }
    MotorLoad3::clone(copied);
    copied->mKind = mKind;
    copied->mSynchronous = mSynchronous;
    copied->mTransient = mTransient;
    copied->mSubtransient = mSubtransient;
    copied->mTransientTime = mTransientTime;
    copied->mSubtransientTime = mSubtransientTime;
    copied->mLeakage = mLeakage;
    copied->mE1 = mE1;
    copied->mSe1 = mSe1;
    copied->mE2 = mE2;
    copied->mSe2 = mSe2;
    copied->mTorqueExponent = mTorqueExponent;
    copied->mTorque = mTorque;
    copied->mStartingTorque = mStartingTorque;
    copied->mVoltageLimit = mVoltageLimit;
    copied->mVoltageDelay = mVoltageDelay;
    copied->mFrequencyLimit = mFrequencyLimit;
    copied->mFrequencyDelay = mFrequencyDelay;
    copied->mPmult = mPmult;
    copied->mVi = mVi;
    copied->mTi = mTi;
    copied->mTb = mTb;
    copied->mR2 = mR2;
    copied->mX2 = mX2;
    copied->mMotorType = mMotorType;
    copied->mTripped = mTripped;
    copied->mVoltagePickup = mVoltagePickup;
    copied->mFrequencyPickup = mFrequencyPickup;
    copied->mSaturation = mSaturation;
    copied->mVoltageCommitted = mVoltageCommitted;
    copied->mStarting = mStarting;
    return copied;
}
void ImportedInductionMotor::set(std::string_view parameterName, double value, units::unit unit)
{
    if ((parameterName == "it" || parameterName == "mtype") && value != 1.0 && value != 2.0) {
        throw InvalidParameterValue("CIM5BL motor type must be 1 or 2");
    }
    if (parameterName == "p") {
        Pmot = units::convert(value, unit, units::puMW, systemBasePower, localBaseVoltage);
        P = Pmot;
        return;
    }
    if (parameterName == "q") {
        Q = units::convert(value, unit, units::puMW, systemBasePower, localBaseVoltage);
        return;
    }
    if (!isSetHandled(getModelDescription().trySet(*this, parameterName, value, unit))) {
        MotorLoad3::set(parameterName, value, unit);
    }
}
void ImportedInductionMotor::configureCircuit()
{
    if (mKind == Kind::CIM5BL) {
        mLeakage = x;
        mSynchronous = x + xm;
        mTransient = x + (x1 * xm / (x1 + xm));
        mTransientTime = (x1 + xm) / (systemBaseFrequency * r1);
        if (mMotorType != 1 && mMotorType != 2) {
            throw InvalidParameterValue("CIM5BL IT must be 1 or 2");
        }
        if (r1 <= 0.0 || x1 <= 0.0 || xm <= 0.0 || x < 0.0) {
            throw InvalidParameterValue("CIM5BL invalid rotor circuit");
        }
        if (mR2 < 0.0 || mX2 < 0.0 || ((mR2 == 0.0) != (mX2 == 0.0))) {
            throw InvalidParameterValue("CIM5BL requires both second-rotor parameters or neither");
        }
        if (mR2 == 0.0 && mX2 == 0.0) {
            mSubtransientTime = 0.0;
        } else if (mMotorType == 2) {
            mTransient = x + (xm * (x1 + mX2) / (x1 + mX2 + xm));
            mTransientTime = (x1 + mX2 + xm) / (systemBaseFrequency * mR2);
            mSubtransientTime = (((x1 + xm) * mX2) / (x1 + xm + mX2)) / (systemBaseFrequency * r1);
            mSubtransient = mTransient;
        } else {
            mSubtransient = x + ((x1 * mX2 * xm) / ((x1 * mX2) + (x1 * xm) + (mX2 * xm)));
            mSubtransientTime = (mX2 + (x1 * xm / (x1 + xm))) / (systemBaseFrequency * mR2);
        }
        if (mBase == 0.0) {
            mBase = mPmult * Pmot * systemBasePower;
        }
        mVoltageLimit = mVi;
        mVoltageDelay = (mTi + mTb) * (2.0 * kPI) / systemBaseFrequency;
    }
    for (const double value : {mSynchronous,
                               mTransient,
                               mTransientTime,
                               mSubtransient,
                               mSubtransientTime,
                               mLeakage,
                               r,
                               H,
                               mBase,
                               mTorqueExponent,
                               mE1,
                               mSe1,
                               mE2,
                               mSe2,
                               mVoltageLimit,
                               mVoltageDelay,
                               mFrequencyLimit,
                               mFrequencyDelay,
                               mPmult,
                               mVi,
                               mTi,
                               mTb,
                               mStartingTorque}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("induction motor nonfinite parameter");
        }
    }
    if (H <= 0.0 || mBase <= 0.0 || r < 0.0 || mTransientTime <= 0.0 || mSubtransientTime < 0.0 ||
        mSynchronous <= mTransient || mTransient <= mLeakage || mLeakage < 0.0 ||
        (mSubtransientTime > 0.0 && (mSubtransient < mLeakage || mSubtransient > mTransient)) ||
        mTorqueExponent < 0.0 || mVoltageDelay < 0.0 || mFrequencyDelay < 0.0 || mSe1 < 0.0 ||
        mSe2 < 0.0 || mTi < 0.0 || mTb < 0.0 || mStartingTorque < 0.0 || mPmult <= 0.0) {
        throw InvalidParameterValue(
            "induction motor invalid reactance, time constant, base, or protection");
    }
    x0 = mSynchronous;
    xp = mTransient;
    T0p = mTransientTime;
    scale = mBase / systemBasePower;
    mSaturation.setType(utilities::Saturation::SaturationType::NONE);
    if (mSe1 != 0.0 || mSe2 != 0.0) {
        if (mE1 <= 0.0 || mE2 <= mE1 || mSe2 <= mSe1) {
            throw InvalidParameterValue("induction motor invalid saturation points");
        }
        mSaturation.setType(utilities::Saturation::SaturationType::CUTOFF_SCALED_QUADRATIC);
        mSaturation.setParam(mE1, mSe1, mE2, mSe2);
    }
}
ImportedInductionMotor::Equations ImportedInductionMotor::equations(const IOdata& inputs,
                                                                    const double currents[],
                                                                    const double states[],
                                                                    bool powerflow) const
{
    Equations result{};
    std::array<Scalar, 7> state{};
    for (index_t index = 0; index < rotorStates() + (powerflow ? 0 : 2); ++index) {
        state[index] = Scalar::stateVariable(states[index], index);
    }
    auto currentReal = Scalar::constant(currents[0]);
    currentReal.algebraic[0] = 1.0;
    auto currentImaginary = Scalar::constant(currents[1]);
    currentImaginary.algebraic[1] = 1.0;
    const double voltage = inputs[0] * Vcontrol;
    const double angle = inputs[1];
    auto voltageReal = Scalar::constant(-voltage * std::sin(angle));
    voltageReal.input[0] = -Vcontrol * std::sin(angle);
    voltageReal.input[1] = -voltage * std::cos(angle);
    auto voltageImaginary = Scalar::constant(voltage * std::cos(angle));
    voltageImaginary.input[0] = Vcontrol * std::cos(angle);
    voltageImaginary.input[1] = -voltage * std::sin(angle);
    const bool subtransient = rotorStates() == 5;
    const double coupling =
        subtransient ? (mTransient - mSubtransient) / (mTransient - mLeakage) : 0.0;
    const auto internalVoltageReal = ((1.0 - coupling) * state[1]) + (coupling * state[3]);
    const auto internalVoltageImaginary = ((1.0 - coupling) * state[2]) + (coupling * state[4]);
    const double reactance = subtransient ? mSubtransient : mTransient;
    result.currents[0] = voltageImaginary - internalVoltageImaginary - r * currentImaginary -
        reactance * currentReal;
    result.currents[1] =
        voltageReal - internalVoltageReal - r * currentReal + reactance * currentImaginary;
    result.power = signal_math::multiplySignals(voltageReal, currentReal) +
        signal_math::multiplySignals(voltageImaginary, currentImaginary);
    if (mTripped && !powerflow) {
        result.currents[0] = currentReal;
        result.currents[1] = currentImaginary;
        return result;
    }
    const auto electrical = signal_math::multiplySignals(internalVoltageReal, currentReal) +
        signal_math::multiplySignals(internalVoltageImaginary, currentImaginary);
    const double speed = std::max(0.0, 1.0 - state[0].value);
    const auto torque = signal_math::applyFunction(state[0],
                                                   mTorque * std::pow(speed, mTorqueExponent),
                                                   speed > 0.0 && mTorqueExponent != 0.0 ?
                                                       -mTorque * mTorqueExponent *
                                                           std::pow(speed, mTorqueExponent - 1.0) :
                                                       0.0);
    result.rates[0] = powerflow ? result.power - Scalar::constant(Pmot / scale) :
                                  signal_math::scaleSignal(torque - electrical, 1.0 / (2.0 * H));
    if (!powerflow && state[0].value >= 1.0 && result.rates[0].value > 0.0) {
        result.rates[0] = Scalar::constant(0.0);
    }
    const auto magnitudeSquared =
        signal_math::multiplySignals(internalVoltageReal, internalVoltageReal) +
        signal_math::multiplySignals(internalVoltageImaginary, internalVoltageImaginary);
    const double magnitude = std::sqrt(magnitudeSquared.value);
    const auto norm = signal_math::applyFunction(magnitudeSquared,
                                                 magnitude,
                                                 magnitude > 0.0 ? 0.5 / magnitude : 0.0);
    const auto saturation = mSaturation.evaluate(magnitude);
    const auto factor =
        signal_math::applyFunction(norm,
                                   magnitude > 0.0 ? saturation.value / magnitude : 0.0,
                                   magnitude > 0.0 ?
                                       ((saturation.derivative * magnitude) - saturation.value) /
                                           (magnitude * magnitude) :
                                       0.0);
    const auto rotorVoltageDifferenceReal = subtransient ?
        state[1] - state[3] - ((mTransient - mLeakage) * currentImaginary) :
        Scalar::constant(0.0);
    const auto rotorVoltageDifferenceImaginary = subtransient ?
        state[2] - state[4] + ((mTransient - mLeakage) * currentReal) :
        Scalar::constant(0.0);
    result.rates[1] = (systemBaseFrequency * signal_math::multiplySignals(state[0], state[2])) -
        signal_math::scaleSignal(state[1] +
                                     ((mSynchronous - mTransient) *
                                      (currentImaginary +
                                       ((coupling / (mTransient - mLeakage)) *
                                        rotorVoltageDifferenceReal))) -
                                     signal_math::multiplySignals(internalVoltageImaginary, factor),
                                 1.0 / mTransientTime);
    result.rates[2] = ((-systemBaseFrequency) * signal_math::multiplySignals(state[0], state[1])) -
        signal_math::scaleSignal(state[2] -
                                     ((mSynchronous - mTransient) *
                                      (currentReal -
                                       ((coupling / (mTransient - mLeakage)) *
                                        rotorVoltageDifferenceImaginary))) +
                                     signal_math::multiplySignals(internalVoltageReal, factor),
                                 1.0 / mTransientTime);
    if (subtransient) {
        result.rates[3] = (systemBaseFrequency * signal_math::multiplySignals(state[0], state[4])) +
            signal_math::scaleSignal(rotorVoltageDifferenceReal, 1.0 / mSubtransientTime);
        result.rates[4] =
            ((-systemBaseFrequency) * signal_math::multiplySignals(state[0], state[3])) +
            signal_math::scaleSignal(rotorVoltageDifferenceImaginary, 1.0 / mSubtransientTime);
    }
    if (!powerflow) {
        result.rates[rotorStates()] = Scalar::constant(mVoltagePickup ? 1.0 : 0.0);
        result.rates[rotorStates() + 1] = Scalar::constant(mFrequencyPickup ? 1.0 : 0.0);
    }
    return result;
}
void ImportedInductionMotor::initializeEquilibrium(const IOdata& inputs)
{
    const index_t count = rotorStates() + 2;
    m_state.assign(static_cast<std::size_t>(count) + 2U, 0.0);
    const double voltage = std::max(inputs[0], 0.1);
    m_state[1] = Pmot / scale / voltage;
    m_state[2] = 0.01;
    m_state[3] = (-(voltage * std::sin(inputs[1]))) - (r * m_state[0]) + (mTransient * m_state[1]);
    m_state[4] = (voltage * std::cos(inputs[1])) - (r * m_state[1]) - (mTransient * m_state[0]);
    if (rotorStates() == 5) {
        m_state[5] = m_state[3];
        m_state[6] = m_state[4];
    }
    auto norm = [&](const std::vector<double>& state) {
        const auto result = equations(inputs, state.data(), state.data() + 2, true);
        double error =
            std::max(std::abs(result.currents[0].value), std::abs(result.currents[1].value));
        for (index_t index = 0; index < rotorStates(); ++index) {
            error = std::max(error, std::abs(result.rates[index].value));
        }
        return error;
    };
    for (int iteration = 0; iteration < 100; ++iteration) {
        const auto result = equations(inputs, m_state.data(), m_state.data() + 2, true);
        const double error = norm(m_state);
        if (error < 1e-9) {
            const double coupling =
                rotorStates() == 5 ? (mTransient - mSubtransient) / (mTransient - mLeakage) : 0.0;
            const double internalVoltageReal =
                ((1.0 - coupling) * m_state[3]) + (coupling * m_state[5]);
            const double internalVoltageImaginary =
                ((1.0 - coupling) * m_state[4]) + (coupling * m_state[6]);
            const double electrical =
                (internalVoltageReal * m_state[0]) + (internalVoltageImaginary * m_state[1]);
            mTorque = electrical / std::pow(std::max(1e-8, 1.0 - m_state[2]), mTorqueExponent);
            return;
        }
        double matrix[7][8]{};
        for (index_t row = 0; row < count; ++row) {
            const auto& equation = row < 2 ? result.currents[row] : result.rates[row - 2];
            for (index_t column = 0; column < count; ++column) {
                matrix[row][column] =
                    column < 2 ? equation.algebraic[column] : equation.state[column - 2];
            }
            matrix[row][count] = -equation.value;
        }
        for (index_t column = 0; column < count; ++column) {
            index_t pivot = column;
            for (index_t row = column + 1; row < count; ++row) {
                if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column])) {
                    pivot = row;
                }
            }
            if (std::abs(matrix[pivot][column]) < 1e-14) {
                throw InvalidParameterValue("induction motor singular equilibrium");
            }
            for (index_t entry = column; entry <= count; ++entry) {
                std::swap(matrix[column][entry], matrix[pivot][entry]);
            }
            const double divisor = matrix[column][column];
            for (index_t entry = column; entry <= count; ++entry) {
                matrix[column][entry] /= divisor;
            }
            for (index_t row = 0; row < count; ++row) {
                if (row == column) {
                    continue;
                }
                const double factor = matrix[row][column];
                for (index_t entry = column; entry <= count; ++entry) {
                    matrix[row][entry] -= factor * matrix[column][entry];
                }
            }
        }
        double damping = 1.0;
        bool accepted = false;
        for (int trial = 0; trial < 20; ++trial) {
            auto state = m_state;
            for (index_t index = 0; index < count; ++index) {
                state[index] += damping * matrix[index][count];
            }
            if (state[2] > -0.01 && state[2] < 1.0 && norm(state) < error) {
                m_state = std::move(state);
                accepted = true;
                break;
            }
            damping *= 0.5;
        }
        if (!accepted) {
            throw InvalidParameterValue(
                "induction motor equilibrium exceeds the stable operating range");
        }
    }
    throw InvalidParameterValue("induction motor equilibrium did not converge");
}
void ImportedInductionMotor::pFlowObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    configureCircuit();
    GridLoad::pFlowObjectInitializeA(time, flags);
    if (bus == nullptr || Pmot < 0.0 || !std::isfinite(Pmot)) {
        throw InvalidParameterValue("induction motor requires a bus and nonnegative demand");
    }
    initializeEquilibrium({bus->getVoltage(), bus->getAngle(), 1.0});
    loadStateSizes(cLocalSolverMode);
    setOffset(0, cLocalSolverMode);
}
void ImportedInductionMotor::dynObjectInitializeA(CoreTime time,
                                                  [[maybe_unused]] std::uint32_t flags)
{
    configureCircuit();
    prevTime = time;
    mTripped = mVoltagePickup = mFrequencyPickup = mVoltageCommitted = false;
    offsets.local().local.algRoots = 5;
    opFlags.set(HAS_ROOTS);
}
void ImportedInductionMotor::dynObjectInitializeB(const IOdata& inputs,
                                                  [[maybe_unused]] const IOdata& desired,
                                                  [[maybe_unused]] IOdata& fieldSet)
{
    if (mStarting) {
        m_state.assign(static_cast<std::size_t>(rotorStates()) + 4U, 0.0);
        m_state[2] = 1.0;
        mTorque = mStartingTorque > 0.0 ? mStartingTorque : Pmot / scale;
        updateCurrents(inputs, emptyStateData, cLocalSolverMode);
    } else {
        initializeEquilibrium(inputs);
    }
    m_dstate_dt.assign(m_state.size(), 0.0);
    rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
}
StateSizes ImportedInductionMotor::localStateSizes(const SolverMode& mode) const
{
    StateSizes sizes;
    sizes.algSize = isDynamic(mode) ? 2 : rotorStates() + 2;
    if (isDynamic(mode) && !isAlgebraicOnly(mode)) {
        sizes.diffSize = rotorStates() + 2;
    }
    return sizes;
}
count_t ImportedInductionMotor::localJacobianCount([[maybe_unused]] const SolverMode& mode) const
{
    return 100;
}
index_t ImportedInductionMotor::solverIndex(index_t index, const SolverMode& mode) const
{
    const auto& active = offsets.getOffsets(mode);
    if (index >= rotorStates() + (isDynamic(mode) ? 4 : 2)) {
        return kInvalidLocation;
    }
    if (isDynamic(mode) && index >= 2) {
        return hasDifferential(mode) && active.diffOffset != kNullLocation ?
            active.diffOffset + index - 2 :
            kNullLocation;
    }
    return hasAlgebraic(mode) && active.algOffset != kNullLocation ? active.algOffset + index :
                                                                     kNullLocation;
}
void ImportedInductionMotor::residual(const IOdata& inputs,
                                      const StateData& data,
                                      double residual[],
                                      const SolverMode& mode)
{
    const auto loc = offsets.getLocations(data, residual, mode, this);
    const double* states = isDynamic(mode) ? loc.diffStateLoc : loc.algStateLoc + 2;
    const auto result = equations(inputs, loc.algStateLoc, states, !isDynamic(mode));
    if (hasAlgebraic(mode)) {
        for (index_t index = 0; index < 2; ++index) {
            loc.destLoc[index] = result.currents[index].value;
        }
    }
    if (!isDynamic(mode)) {
        for (index_t index = 0; index < rotorStates(); ++index) {
            loc.destLoc[index + 2] = result.rates[index].value;
        }
    } else if (hasDifferential(mode)) {
        for (index_t index = 0; index < rotorStates() + 2; ++index) {
            loc.destDiffLoc[index] = result.rates[index].value - loc.dstateLoc[index];
        }
    }
}
void ImportedInductionMotor::derivative(const IOdata& inputs,
                                        const StateData& data,
                                        double rates[],
                                        const SolverMode& mode)
{
    if (!hasDifferential(mode)) {
        return;
    }
    const auto loc = offsets.getLocations(data, rates, mode, this);
    const auto result = equations(inputs, loc.algStateLoc, loc.diffStateLoc, false);
    for (index_t index = 0; index < rotorStates() + 2; ++index) {
        loc.destDiffLoc[index] = result.rates[index].value;
    }
}
void ImportedInductionMotor::jacobianElements(const IOdata& inputs,
                                              const StateData& data,
                                              MatrixData<double>& matrix,
                                              const IOlocs& locations,
                                              const SolverMode& mode)
{
    const auto loc = offsets.getLocations(data, mode, this);
    const double* states = isDynamic(mode) ? loc.diffStateLoc : loc.algStateLoc + 2;
    const auto result = equations(inputs, loc.algStateLoc, states, !isDynamic(mode));
    auto write = [&](index_t row, const Scalar& equation) {
        if (hasAlgebraic(mode)) {
            for (index_t index = 0; index < 2; ++index) {
                if (equation.algebraic[index] != 0.0) {
                    matrix.assign(row, loc.algOffset + index, equation.algebraic[index]);
                }
            }
        }
        if (!isDynamic(mode) || hasDifferential(mode)) {
            const auto offset = isDynamic(mode) ? loc.diffOffset : loc.algOffset + 2;
            for (index_t index = 0; index < (isDynamic(mode) ? rotorStates() + 2 : rotorStates());
                 ++index) {
                if (equation.state[index] != 0.0) {
                    matrix.assign(row, offset + index, equation.state[index]);
                }
            }
        }
        for (index_t index = 0; index < 3 && std::cmp_less(index, locations.size()); ++index) {
            if (equation.input[index] != 0.0) {
                matrix.assignCheckCol(row, locations[index], equation.input[index]);
            }
        }
    };
    if (hasAlgebraic(mode)) {
        for (index_t index = 0; index < 2; ++index) {
            write(loc.algOffset + index, result.currents[index]);
        }
    }
    if (!isDynamic(mode)) {
        for (index_t index = 0; index < rotorStates(); ++index) {
            write(loc.algOffset + 2 + index, result.rates[index]);
        }
    } else if (hasDifferential(mode)) {
        for (index_t index = 0; index < rotorStates() + 2; ++index) {
            auto rate = result.rates[index];
            rate.state[index] -= data.cj;
            write(loc.diffOffset + index, rate);
        }
    }
}
void ImportedInductionMotor::algebraicUpdate(const IOdata& inputs,
                                             const StateData& data,
                                             double update[],
                                             const SolverMode& mode,
                                             [[maybe_unused]] double jacobianAlpha)
{
    if (!hasAlgebraic(mode) || !isDynamic(mode)) {
        return;
    }
    const auto loc = offsets.getLocations(data, update, mode, this);
    if (mTripped) {
        loc.destLoc[0] = loc.destLoc[1] = 0.0;
        return;
    }
    const double coupling =
        rotorStates() == 5 ? (mTransient - mSubtransient) / (mTransient - mLeakage) : 0.0;
    const double internalVoltageReal =
        ((1.0 - coupling) * loc.diffStateLoc[1]) + (coupling * loc.diffStateLoc[3]);
    const double internalVoltageImaginary =
        ((1.0 - coupling) * loc.diffStateLoc[2]) + (coupling * loc.diffStateLoc[4]);
    const double reactance = rotorStates() == 5 ? mSubtransient : mTransient;
    const double voltageReal =
        (-(inputs[0] * Vcontrol * std::sin(inputs[1]))) - internalVoltageReal;
    const double voltageImaginary =
        (inputs[0] * Vcontrol * std::cos(inputs[1])) - internalVoltageImaginary;
    const double denominator = (r * r) + (reactance * reactance);
    loc.destLoc[0] = ((r * voltageReal) + (reactance * voltageImaginary)) / denominator;
    loc.destLoc[1] = ((-reactance * voltageReal) + (r * voltageImaginary)) / denominator;
}
void ImportedInductionMotor::updateCurrents(const IOdata& inputs,
                                            const StateData& data,
                                            const SolverMode& mode)
{
    algebraicUpdate(inputs, data, m_state.data(), mode, 1.0);
}
void ImportedInductionMotor::ioPartialDerivatives(const IOdata& inputs,
                                                  const StateData& data,
                                                  MatrixData<double>& matrix,
                                                  const IOlocs& locations,
                                                  const SolverMode& mode)
{
    const auto loc = offsets.getLocations(data, mode, this);
    const double real = loc.algStateLoc[0] * scale * motorOutputFraction() * Vcontrol;
    const double imaginary = loc.algStateLoc[1] * scale * motorOutputFraction() * Vcontrol;
    const double sine = std::sin(inputs[1]);
    const double cosine = std::cos(inputs[1]);
    matrix.assignCheckCol(POUT_LOCATION, locations[0], (-sine * real) + (cosine * imaginary));
    matrix.assignCheckCol(QOUT_LOCATION, locations[0], (cosine * real) + (sine * imaginary));
    matrix.assignCheckCol(POUT_LOCATION,
                          locations[1],
                          inputs[0] * ((-cosine * real) - (sine * imaginary)));
    matrix.assignCheckCol(QOUT_LOCATION,
                          locations[1],
                          inputs[0] * ((-sine * real) + (cosine * imaginary)));
}
bool ImportedInductionMotor::voltagePickup(const IOdata& inputs) const
{
    return mVoltageLimit > 0.0 && mVoltageDelay < 999.0 &&
        (mVoltageCommitted || inputs[0] < mVoltageLimit);
}
bool ImportedInductionMotor::frequencyPickup(const IOdata& inputs) const
{
    const double frequency = inputs.size() > 2 && std::isfinite(inputs[2]) ? inputs[2] : 1.0;
    return mFrequencyLimit > 0.0 && mFrequencyDelay < 999.0 &&
        std::abs(frequency - 1.0) * systemBaseFrequency / (2.0 * kPI) > mFrequencyLimit;
}
void ImportedInductionMotor::trip()
{
    if (mTripped) {
        return;
    }
    mTripped = true;
    m_state[0] = m_state[1] = 0.0;
    std::fill(m_dstate_dt.begin(), m_dstate_dt.end(), 0.0);
    alert(this, JAC_COUNT_CHANGE);
}
ChangeCode ImportedInductionMotor::rootCheck(const IOdata& inputs,
                                             const StateData& data,
                                             const SolverMode& mode,
                                             [[maybe_unused]] CheckLevel level)
{
    if (mTripped) {
        return ChangeCode::NO_CHANGE;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const bool voltage = voltagePickup(inputs);
    const bool frequency = frequencyPickup(inputs);
    bool changed = voltage != mVoltagePickup || frequency != mFrequencyPickup;
    if (mKind == Kind::CIM5BL && voltage && !mVoltageCommitted &&
        loc.diffStateLoc[rotorStates()] >= mTi * (2.0 * kPI) / systemBaseFrequency) {
        mVoltageCommitted = true;
        changed = true;
    }
    bool reset = false;
    if (!voltage) {
        reset = reset || m_state[rotorStates() + 2] != 0.0;
        m_state[rotorStates() + 2] = 0.0;
    }
    if (!frequency) {
        reset = reset || m_state[rotorStates() + 3] != 0.0;
        m_state[rotorStates() + 3] = 0.0;
    }
    mVoltagePickup = voltage;
    mFrequencyPickup = frequency;
    if (m_dstate_dt.size() == m_state.size()) {
        m_dstate_dt[rotorStates() + 2] = voltage ? 1.0 : 0.0;
        m_dstate_dt[rotorStates() + 3] = frequency ? 1.0 : 0.0;
    }
    if ((voltage && loc.diffStateLoc[rotorStates()] >= mVoltageDelay - 1e-9) ||
        (frequency && loc.diffStateLoc[rotorStates() + 1] >= mFrequencyDelay - 1e-9)) {
        trip();
        changed = true;
    }
    if (changed || reset) {
        // Reinitialize from the cached post-event state, including timer resets.
        // A sparse Jacobian refresh alone does not propagate DAE state changes.
        alert(this, STATE_COUNT_CHANGE);
    }
    return changed || reset ? ChangeCode::JACOBIAN_CHANGE : ChangeCode::NO_CHANGE;
}
void ImportedInductionMotor::rootTest(const IOdata& inputs,
                                      const StateData& data,
                                      double roots[],
                                      const SolverMode& mode)
{
    const auto offset = offsets.getRootOffset(mode);
    if (offset == kNullLocation) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const double frequency = inputs.size() > 2 ? inputs[2] : 1.0;
    roots[offset] = mVoltageLimit > 0.0 && !mTripped ? inputs[0] - mVoltageLimit : 1.0;
    roots[offset + 1] =
        mVoltagePickup && !mTripped ? mVoltageDelay - loc.diffStateLoc[rotorStates()] : 1.0;
    roots[offset + 2] = mFrequencyLimit > 0.0 && !mTripped ?
        mFrequencyLimit - ((std::abs(frequency - 1.0) * systemBaseFrequency) / (2.0 * kPI)) :
        1.0;
    roots[offset + 3] =
        mFrequencyPickup && !mTripped ? mFrequencyDelay - loc.diffStateLoc[rotorStates() + 1] : 1.0;
    roots[offset + 4] = mKind == Kind::CIM5BL && mVoltagePickup && !mVoltageCommitted && !mTripped ?
        ((mTi * (2.0 * kPI)) / systemBaseFrequency) - loc.diffStateLoc[rotorStates()] :
        1.0;
}
void ImportedInductionMotor::rootTrigger([[maybe_unused]] CoreTime time,
                                         const IOdata& inputs,
                                         const std::vector<int>& mask,
                                         const SolverMode& mode)
{
    auto eventInputs = inputs;
    const auto offset = offsets.getRootOffset(mode);
    if (offset >= 0) {
        const auto voltageRoot = static_cast<std::size_t>(offset);
        if (voltageRoot < mask.size() && mask[voltageRoot] != 0) {
            eventInputs[0] =
                std::nextafter(mVoltageLimit,
                               mVoltagePickup ? std::numeric_limits<double>::infinity() : 0.0);
        }
        const auto frequencyRoot = voltageRoot + 2U;
        if (frequencyRoot < mask.size() && mask[frequencyRoot] != 0) {
            const double frequency = inputs.size() > 2 ? inputs[2] : 1.0;
            const double boundary = 1.0 +
                std::copysign(mFrequencyLimit * (2.0 * kPI) / systemBaseFrequency, frequency - 1.0);
            eventInputs.resize(std::max<std::size_t>(3, eventInputs.size()), 1.0);
            double direction = std::numeric_limits<double>::infinity();
            if (mFrequencyPickup) {
                direction = 1.0;
            } else if (frequency < 1.0) {
                direction = 0.0;
            }
            eventInputs[2] = std::nextafter(boundary, direction);
        }
    }
    rootCheck(eventInputs, emptyStateData, mode, CheckLevel::FULL_CHECK);
}
void ImportedInductionMotor::timestep(CoreTime time,
                                      const IOdata& inputs,
                                      [[maybe_unused]] const SolverMode& mode)
{
    double remaining = time - prevTime;
    if (remaining < 0.0) {
        throw InvalidParameterValue("motor timestep moved backwards");
    }
    const double limit = 0.1 *
        (mSubtransientTime > 0.0 ? std::min(mTransientTime, mSubtransientTime) : mTransientTime);
    while (remaining > 1e-12) {
        rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        double step = std::min(remaining, limit);
        if (mVoltagePickup && !mTripped) {
            step = std::min(step, std::max(1e-10, mVoltageDelay - m_state[rotorStates() + 2]));
            if (mKind == Kind::CIM5BL && !mVoltageCommitted) {
                step = std::min(step,
                                std::max(1e-10,
                                         ((mTi * (2.0 * kPI)) / systemBaseFrequency) -
                                             m_state[rotorStates() + 2]));
            }
        }
        if (mFrequencyPickup && !mTripped) {
            step = std::min(step, std::max(1e-10, mFrequencyDelay - m_state[rotorStates() + 3]));
        }
        auto first = equations(inputs, m_state.data(), m_state.data() + 2, false);
        auto predicted = m_state;
        for (index_t index = 0; index < rotorStates() + 2; ++index) {
            predicted[index + 2] += step * first.rates[index].value;
        }
        const StateData prediction(time, predicted.data());
        algebraicUpdate(inputs, prediction, predicted.data(), cLocalSolverMode, 1.0);
        const auto second = equations(inputs, predicted.data(), predicted.data() + 2, false);
        for (index_t index = 0; index < rotorStates() + 2; ++index) {
            m_state[index + 2] +=
                0.5 * step * (first.rates[index].value + second.rates[index].value);
        }
        updateCurrents(inputs, emptyStateData, cLocalSolverMode);
        remaining -= step;
    }
    rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
    prevTime = time;
}
const ModelDescription& MotorLoadMOTOR1::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<MotorLoadMOTOR1>("MotorLoadMOTOR1",
                                                  &ImportedInductionMotor::getModelDescription(),
                                                  {});
    return description;
}
CoreObject* MotorLoadMOTOR1::clone(CoreObject* object) const
{
    return ImportedInductionMotor::clone(object);
}

const ModelDescription& MotorLoadCIMTR2::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<MotorLoadCIMTR2>("MotorLoadCIMTR2",
                                                  &ImportedInductionMotor::getModelDescription(),
                                                  {});
    return description;
}
CoreObject* MotorLoadCIMTR2::clone(CoreObject* object) const
{
    return ImportedInductionMotor::clone(object);
}

const ModelDescription& MotorLoadCIM5BL::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<MotorLoadCIM5BL>("MotorLoadCIM5BL",
                                                  &ImportedInductionMotor::getModelDescription(),
                                                  {});
    return description;
}
CoreObject* MotorLoadCIM5BL::clone(CoreObject* object) const
{
    return ImportedInductionMotor::clone(object);
}

}  // namespace griddyn::loads
