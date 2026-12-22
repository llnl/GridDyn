/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "GridLabDLoad.h"

#include "../GridBus.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "coupling/GhostSwingBusManager.h"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/vectorOps.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// #define SGS_DEBUG
namespace griddyn::loads {
static TypeFactory<GridLabDLoad>
    gGridLabDLoadFactory("load", std::to_array<std::string_view>({"gridlabd", "gridlab"}));
// constants for rotating a complex number by +120 and -120 degrees
static const std::complex<double> ROT_POSITIVE_120(-0.5, sqrt(3.0) / 2.0);
static const std::complex<double> ROT_NEGATIVE_120(-0.5, -sqrt(3.0) / 2.0);

#define CONJUGATE 1

const ModelDescription& GridLabDLoad::getModelDescription() const
{
    static const auto description = ModelDescription::define<GridLabDLoad>(
        "GridLabDLoad",
        &RampLoad::getModelDescription(),
        {parameter({"mult", "multiplier"}, &GridLabDLoad::m_mult, units::one, "A load multiplier"),
         parameter({"spread", "band"},
                   &GridLabDLoad::spread,
                   units::one,
                   "The voltage spread to use when calculating the parameters",
                   [](double value) { return std::abs(value) > kMin_Res; }),
         flag({"bounds", "usebounds"}, &GridLabDLoad::opFlags, USES_BOUNDS_FLAG, "Bounds"),
         flag({"dual", "dualmode"}, &GridLabDLoad::opFlags, DUAL_MODE_FLAG, "Dual"),
         flag({"lineartriple"}, &GridLabDLoad::opFlags, LINEARIZE_TRIPLE, "Lineartriple"),
         command({"detail"}, units::defunit, "Configure detail", ModelFieldType::STRING),
         command({"mode", "coupling", "dyncoupling"},
                 units::defunit,
                 "Configure mode",
                 ModelFieldType::STRING),
         command(
             {"pflow", "pflowcoupling"}, units::defunit, "Configure pflow", ModelFieldType::STRING),
         command({"file"}, units::defunit, "Append a GridLAB-D input file", ModelFieldType::STRING),
         indexedCommand({"file", "file_", "file#"},
                        units::defunit,
                        "Set a GridLAB-D instance input file",
                        ModelFieldType::STRING),
         command({"workdir"},
                 units::defunit,
                 "Set unspecified instance working directories",
                 ModelFieldType::STRING),
         indexedCommand({"workdir"},
                        units::defunit,
                        "Set an instance working directory",
                        ModelFieldType::STRING)});
    return description;
}

GridLabDLoad::GridLabDLoad(const std::string& objName): RampLoad(objName)
{
    enableUpdates();
}
GridLabDLoad::~GridLabDLoad() = default;

void GridLabDLoad::gridLabDInitialize()
{
    if (!opFlags[FILE_SENT_FLAG]) {
        auto gsm = GhostSwingBusManager::instance();
        if (gsm) {
            task_id.resize(gridlabDfile.size());
            if (opFlags[DUAL_MODE_FLAG]) {
                forward_task_id.resize(gridlabDfile.size());
            }
            for (size_t kk = 0; kk < gridlabDfile.size(); ++kk) {
                task_id[kk] = gsm->createGridlabDInstance("--workdir " + workdir[kk] + " " +
                                                          gridlabDfile[kk]);
                if (opFlags[DUAL_MODE_FLAG]) {
                    forward_task_id[kk] = gsm->createGridlabDInstance("--workdir " + workdir[kk] +
                                                                      " " + gridlabDfile[kk]);
                }
            }

            opFlags.set(FILE_SENT_FLAG);
#ifndef GRIDDYN_ENABLE_MPI
            for (size_t kk = 0; kk < gridlabDfile.size(); ++kk) {
                if (!(dummy_load[kk])) {
                    dummy_load[kk] = std::make_unique<ZipLoad>(0.3, 0.1, "dummy");
                    dummy_load[kk]->set("yp", 0.15);
                    dummy_load[kk]->set("yq", 0.192);
                    dummy_load[kk]->set("ip", 0.22);
                    dummy_load[kk]->set("iq", -0.087);
                }
                gsm->setDummyLoadFunction(task_id[kk],
                                          [=, this](VoltageMessage* voltageMessage,
                                                    CurrentMessage* currentMessage) {
                                              runDummyLoad(static_cast<index_t>(kk),
                                                           voltageMessage,
                                                           currentMessage);
                                          });
                if (opFlags[DUAL_MODE_FLAG]) {
                    dummy_load_forward[kk] =
                        std::unique_ptr<ZipLoad>(static_cast<ZipLoad*>(dummy_load[kk]->clone()));
                }
            }
#endif
        }
    }
}

CoreObject* GridLabDLoad::clone(CoreObject* obj) const
{
    auto* clonedLoad = cloneBase<GridLabDLoad, RampLoad>(this, obj);
    if (clonedLoad == nullptr) {
        return obj;
    }
    clonedLoad->gridlabDfile = gridlabDfile;
    clonedLoad->workdir = workdir;
    clonedLoad->m_mult = m_mult;
    clonedLoad->triggerBound = triggerBound;
    clonedLoad->spread = spread;
    clonedLoad->task_id.resize(task_id.size());
    clonedLoad->forward_task_id.resize(task_id.size());

    clonedLoad->dummy_load.resize(dummy_load.size());
    clonedLoad->dummy_load_forward.resize(dummy_load.size());
    for (size_t kk = 0; kk < dummy_load.size(); ++kk) {
        if (!(clonedLoad->dummy_load[kk])) {
            if (dummy_load[kk]) {
                clonedLoad->dummy_load[kk].reset(
                    static_cast<ZipLoad*>(dummy_load[kk]->clone(nullptr)));
                clonedLoad->dummy_load[kk]->setParent(clonedLoad);
                if (opFlags[DUAL_MODE_FLAG]) {
                    clonedLoad->dummy_load_forward[kk].reset(
                        static_cast<ZipLoad*>(dummy_load[kk]->clone()));
                    clonedLoad->dummy_load_forward[kk]->setParent(clonedLoad);
                }
            }
        } else if (dummy_load[kk]) {
            dummy_load[kk]->clone(clonedLoad->dummy_load[kk].get());
            clonedLoad->dummy_load[kk]->setParent(clonedLoad);
            if (opFlags[DUAL_MODE_FLAG]) {
                dummy_load_forward[kk]->clone(clonedLoad->dummy_load_forward[kk].get());
                clonedLoad->dummy_load_forward[kk]->setParent(clonedLoad);
            }
        }
    }
    clonedLoad->cDetail = cDetail;
    clonedLoad->dynCoupling = dynCoupling;
    clonedLoad->pFlowCoupling = pFlowCoupling;
    return clonedLoad;
}

void GridLabDLoad::add(CoreObject* obj)
{
    if (dynamic_cast<GridLoad*>(obj) != nullptr) {
        for (size_t kk = 0; kk < dummy_load.size(); ++kk) {
            if (dummy_load[kk]) {
                continue;
            }
            dummy_load[kk].reset(static_cast<GridLoad*>(obj));
            obj->setParent(this);
            if (opFlags[DUAL_MODE_FLAG]) {
                dummy_load_forward[kk].reset(static_cast<GridLoad*>(obj->clone()));
                dummy_load_forward[kk]->setParent(this);
            }
            return;
        }
        if (obj->isRoot()) {
            dummy_load.push_back(std::unique_ptr<GridLoad>(static_cast<GridLoad*>(obj)));
            obj->setParent(this);
            if (opFlags[DUAL_MODE_FLAG]) {
                dummy_load_forward.push_back(
                    std::unique_ptr<GridLoad>(static_cast<GridLoad*>(obj->clone())));
                dummy_load_forward.back()->setParent(this);
            }
        }
    } else {
        throw(UnrecognizedObjectException(this));
    }
}

void GridLabDLoad::pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    if (!opFlags[FILE_SENT_FLAG]) {
        gridLabDInitialize();
    }
    m_lastCallTime = time0;
    updateA(time0);
    opFlags[PRE_EX_REQUESTED] = true;
    RampLoad::pFlowObjectInitializeA(time0, flags);
}

void GridLabDLoad::pFlowObjectInitializeB()
{
    updateB();
}
void GridLabDLoad::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    switch (dynCoupling) {
        case CouplingMode::none:
            opFlags.reset(PRE_EX_REQUESTED);
            offsets.local().local.algRoots = 0;
            break;
        case CouplingMode::interval:
            opFlags.reset(PRE_EX_REQUESTED);

            break;
        case CouplingMode::trigger:
            opFlags.reset(PRE_EX_REQUESTED);
            offsets.local().local.algRoots = 1;
            break;

        case CouplingMode::full:
            opFlags.set(PRE_EX_REQUESTED);
            break;
    }
    if (opFlags[DUAL_MODE_FLAG]) {
    }
    RampLoad::dynObjectInitializeA(time0, flags);
}

void GridLabDLoad::dynObjectInitializeB(const IOdata& /*inputs*/,
                                        const IOdata& /*desiredOutput*/,
                                        IOdata& /*fieldSet*/)
{
    if (opFlags[DUAL_MODE_FLAG]) {
    }
}

void GridLabDLoad::timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode)
{
    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    const double angle = inputs[ANGLE_IN_LOCATION];
#ifndef GRIDDYN_ENABLE_MPI
    // if we have a dummy load progress it in time appropriately
    for (auto& dummyLoad : dummy_load) {
        if (dummyLoad) {
            if (dummyLoad->currentTime() < time) {
                dummyLoad->timestep(time, inputs, sMode);
            }
        }
    }

    for (auto& dummyLoad : dummy_load_forward) {
        if (dummyLoad) {
            if (dummyLoad->currentTime() < time) {
                dummyLoad->timestep(time, inputs, sMode);
            }
        }
    }
#else
    (void)sMode;
#endif

    if (cDetail == CouplingDetail::single) {
        runGridLabA(time, inputs);
    } else if (cDetail == CouplingDetail::VDep) {
        run2GridLabA(time, inputs);
    } else {
        run3GridLabA(time, inputs);
    }
    Vprev = voltage;
    Thprev = angle;
    prevTime = time;
}

void GridLabDLoad::updateA(CoreTime time)
{
    const double voltage = bus->getVoltage();
    const double angle = bus->getAngle();
    IOdata inputs(2);
    inputs[VOLTAGE_IN_LOCATION] = voltage;
    inputs[ANGLE_IN_LOCATION] = angle;
#ifndef GRIDDYN_ENABLE_MPI
    // if we have a dummy load progress it in time appropriately
    for (auto& dummyLoad : dummy_load) {
        if (dummyLoad) {
            if (dummyLoad->currentTime() < time) {
                dummyLoad->timestep(time, inputs, cLocalSolverMode);
            }
        }
    }

    for (auto& dummyLoad : dummy_load_forward) {
        if (dummyLoad) {
            if (dummyLoad->currentTime() < time) {
                dummyLoad->timestep(time, inputs, cLocalSolverMode);
            }
        }
    }
#endif

    if (cDetail == CouplingDetail::single) {
        runGridLabA(time, inputs);
    } else if (cDetail == CouplingDetail::VDep) {
        run2GridLabA(time, inputs);
    } else {
        run3GridLabA(time, inputs);
    }
    Vprev = voltage;
    Thprev = angle;
    prevTime = time;
}

CoreTime GridLabDLoad::updateB()
{
    switch (cDetail) {
        case CouplingDetail::single: {
            auto res = runGridLabB(false);
            setP(res[0]);
            setQ(res[1]);
            if (res.size() == 4) {
                double diff = res[2] - res[0];
                dPdt = diff / updatePeriod;
                diff = res[3] - res[1];
                dQdt = diff / updatePeriod;
            }
        } break;

        case CouplingDetail::VDep: {
            auto fitParameters = run2GridLabB(false);
            setP(fitParameters[0]);
            setQ(fitParameters[1]);
            setIp(fitParameters[2]);
            setIq(fitParameters[3]);
            if (fitParameters.size() == 8) {
                double diff = fitParameters[4] - fitParameters[0];
                dPdt = diff / updatePeriod;
                diff = fitParameters[5] - fitParameters[1];
                dQdt = diff / updatePeriod;
                diff = fitParameters[6] - fitParameters[2];
                dIpdt = diff / updatePeriod;
                diff = fitParameters[7] - fitParameters[3];
                dIqdt = diff / updatePeriod;
            }
        } break;

        case CouplingDetail::triple: {
            auto fitParameters = run3GridLabB(false);
            // printf("t=%f deltaP=%e deltaQ=%e deltaIr=%e deltaIq=%e deltaZr=%e deltaZq=%e\n",
            // prevTime, P - LV[0], Q
            // - LV[1], Ir - LV[2], Iq - LV[3], Yp - LV[4], Yq - LV[5]);

            setP(fitParameters[0]);
            setQ(fitParameters[1]);
            setIp(fitParameters[2]);
            setIq(fitParameters[3]);
            setup(fitParameters[4]);
            setYq(fitParameters[5]);

            if (fitParameters.size() == 12) {
                double diff = fitParameters[6] - fitParameters[0];
                dPdt = diff / updatePeriod;
                diff = fitParameters[7] - fitParameters[1];
                dQdt = diff / updatePeriod;
                diff = fitParameters[8] - fitParameters[2];
                dIpdt = diff / updatePeriod;
                diff = fitParameters[9] - fitParameters[3];
                dIqdt = diff / updatePeriod;
                diff = fitParameters[10] - fitParameters[4];
                dYpdt = diff / updatePeriod;
                diff = fitParameters[11] - fitParameters[5];
                dYqdt = diff / updatePeriod;
            }
#ifdef SGS_DEBUG
            std::cout << "SGS : " << prevTime << " : " << name
                      << " GridLabDLoad::updateB realPower = " << getRealPower()
                      << " reactive power = " << getReactivePower() << '\n';
#endif
        } break;

        default:
            assert(false);
    }
    lastTime = prevTime;
    if (prevTime >= nextUpdateTime) {
        nextUpdateTime += updatePeriod;
    }
    return nextUpdateTime;
}

void GridLabDLoad::preEx(const IOdata& inputs, const StateData& stateData, const SolverMode& sMode)
{
    if ((lastSeqID == stateData.seqID) && (stateData.seqID != 0)) {
        return;
    }
    lastSeqID = stateData.seqID;
    const double voltage = inputs[VOLTAGE_IN_LOCATION];

    CouplingMode mode;
    if (!isDynamic(sMode)) {
        mode = pFlowCoupling;
    } else {
        mode = dynCoupling;
    }
    if (mode == CouplingMode::full) {
        if (cDetail == CouplingDetail::single) {
            runGridLabA(stateData.time, inputs);
        } else if (cDetail == CouplingDetail::VDep) {
            run2GridLabA(stateData.time, inputs);
        } else {
            run3GridLabA(stateData.time, inputs);
        }
    } else {
        if (cDetail == CouplingDetail::single) {
            if ((voltage > Vprev + (0.5 * spread)) || (voltage < Vprev - (0.5 * spread))) {
                runGridLabA(stateData.time, inputs);
            }
        } else if (cDetail == CouplingDetail::VDep) {
            if ((voltage > Vprev + spread) || (voltage < Vprev - spread)) {
                run2GridLabA(stateData.time, inputs);
            }
        } else {
            if ((voltage > Vprev + (1.5 * spread)) || (voltage < Vprev - (1.5 * spread))) {
                run3GridLabA(stateData.time, inputs);
            }
        }
    }
}

void GridLabDLoad::updateLocalCache(const IOdata& inputs,
                                    const StateData& stateData,
                                    const SolverMode& sMode)
{
    if (opFlags[WAITING_FLAG]) {
        updateB();
    }
    RampLoad::updateLocalCache(inputs, stateData, sMode);
}

void GridLabDLoad::runGridLabA(CoreTime time, const IOdata& inputs)
{
    assert(!opFlags[WAITING_FLAG]);  // this should not happen;
    logging::trace(this, "calling gridlab load 1A");
    GhostSwingBusManager::cvec phaseVoltages(3);

    auto elapsedTime = time - m_lastCallTime;
    unsigned int tInt = 0;
    // get the right timer interval
    if (elapsedTime > timeOneSecond) {
        tInt = static_cast<int>(elapsedTime.seconds());
        m_lastCallTime += static_cast<double>(tInt);
    }

    // define the A values
    Vprev = inputs[VOLTAGE_IN_LOCATION];
    Thprev = inputs[ANGLE_IN_LOCATION];
    // static double *res=new double[8];
    const double voltage1 = inputs[VOLTAGE_IN_LOCATION] * localBaseVoltage *
        1000.0;  // localBaseVoltage is in KV  we ignore the angle since it shouldn't matter
    phaseVoltages[0] = std::complex<double>(voltage1, 0);
    phaseVoltages[1] = phaseVoltages[0] * ROT_NEGATIVE_120;
    phaseVoltages[2] = phaseVoltages[0] * ROT_POSITIVE_120;

    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        for (size_t kk = 0; kk < task_id.size(); ++kk) {
            gsm->sendVoltageStep(task_id[kk], phaseVoltages, tInt);
            if (opFlags[DUAL_MODE_FLAG]) {
                if (opFlags[DYN_INITIALIZED]) {
                    (void)kk;  // ignore for loop conversion suggestion
                    // GhostSwingBusManager::instance ()->sendVoltageStep (forward_task_id[kk],
                    // Vg, tInt);
                }
            }
        }
        opFlags.set(WAITING_FLAG);
    }
}

std::vector<double> GridLabDLoad::runGridLabB(bool unbalancedAlert)
{
    logging::trace(this, "calling gridlab-d load 1B");
    assert(opFlags[WAITING_FLAG]);  // this should not happen;
    GhostSwingBusManager::cvec totalCurrent(3);
    GhostSwingBusManager::cvec taskCurrent(3);
    GhostSwingBusManager::cvec phaseVoltages(3);

    phaseVoltages[0] = std::complex<double>(Vprev * localBaseVoltage * 1000.0, 0);
    phaseVoltages[1] = phaseVoltages[0] * ROT_NEGATIVE_120;
    phaseVoltages[2] = phaseVoltages[0] * ROT_POSITIVE_120;

    // get the current in a blocking call;
    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        bool firstResponse = true;
        for (auto& tid : task_id) {
            gsm->getCurrent(tid, taskCurrent);
            if (firstResponse) {
                totalCurrent = taskCurrent;
                firstResponse = false;
            } else {
                for (size_t pp = 0; pp < taskCurrent.size(); pp += 3) {
                    totalCurrent[pp] += taskCurrent[pp];
                    totalCurrent[pp + 1] += taskCurrent[pp + 1];
                    totalCurrent[pp + 2] += taskCurrent[pp + 2];
                }
            }
        }

        opFlags.reset(WAITING_FLAG);
    }
#if CONJUGATE
    const std::complex<double> complexPower1 = phaseVoltages[0] * conj(totalCurrent[0]);
    const std::complex<double> complexPower2 = phaseVoltages[1] * conj(totalCurrent[1]);
    const std::complex<double> complexPower3 = phaseVoltages[2] * conj(totalCurrent[2]);
#else
    std::complex<double> complexPower1 = phaseVoltages[0] * totalCurrent[0];
    std::complex<double> complexPower2 = phaseVoltages[1] * totalCurrent[1];
    std::complex<double> complexPower3 = phaseVoltages[2] * totalCurrent[2];
#endif

    const double realPower1 = complexPower1.real();
    double retP = realPower1 + complexPower2.real() + complexPower3.real();
    double retQ = complexPower1.imag() + complexPower2.imag() + complexPower3.imag();
    const double scale = m_mult / (systemBasePower * 1000000.0);
    retP = retP * scale;  // basepower is MW
    retQ = retQ * scale;

#ifdef SGS_DEBUG
    std::cout << "SGS : retP = " << retP << " systemBasePower = " << systemBasePower << '\n';

    std::cout << "SGS : " << prevTime << " : " << name << " GridLabDLoad::runGridLabB P = " << retP
              << " Q = " << retQ << '\n';
#endif

    if (unbalancedAlert) {
        if (((realPower1 / retP) > (1.1 / 3.0)) || ((realPower1 / retP) < (0.9 / 3.0))) {
            alert(this, UNBALANCED_LOAD_ALERT);
        }
    }

    return {retP, retQ};
}

void GridLabDLoad::run2GridLabA(CoreTime time, const IOdata& inputs)
{
    assert(opFlags[WAITING_FLAG] == false);  // this should not happen;
    logging::trace(this, "calling gridlab load 2A");
    GhostSwingBusManager::cvec phaseVoltages(6);

    auto elapsedTime = time - m_lastCallTime;
    int tInt = 0;
    // get the right timer interval
    if (elapsedTime > timeOneSecond) {
        tInt = static_cast<int>(elapsedTime.seconds());
        m_lastCallTime += static_cast<double>(tInt);
    }

    // define the A values
    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    Vprev = inputs[VOLTAGE_IN_LOCATION];
    Thprev = inputs[ANGLE_IN_LOCATION];

    phaseVoltages[3] = std::complex<double>(voltage * localBaseVoltage * 1000.0, 0);
    phaseVoltages[4] = phaseVoltages[3] * ROT_NEGATIVE_120;
    phaseVoltages[5] = phaseVoltages[3] * ROT_POSITIVE_120;

    const double voltageRatio = (voltage + spread) / voltage;
    phaseVoltages[0] = phaseVoltages[3] * voltageRatio;
    phaseVoltages[1] = phaseVoltages[4] * voltageRatio;
    phaseVoltages[2] = phaseVoltages[5] * voltageRatio;
    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        for (size_t kk = 0; kk < task_id.size(); ++kk) {
            GhostSwingBusManager::instance()->sendVoltageStep(task_id[kk], phaseVoltages, tInt);
            if (opFlags[DUAL_MODE_FLAG]) {
                if (opFlags[DYN_INITIALIZED]) {
                    (void)kk;  // ignore for loop conversion suggestion
                    // GhostSwingBusManager::instance ()->sendVoltageStep (forward_task_id[kk],
                    // Vg, tInt);
                }
            }
        }
        opFlags.set(WAITING_FLAG);
    }
}

std::vector<double> GridLabDLoad::run2GridLabB(bool unbalancedAlert)
{
    assert(opFlags[WAITING_FLAG]);  // this should not happen;
    logging::trace(this, "calling gridlab-d load 2B");
    // Model linear dependence on V
    GhostSwingBusManager::cvec totalCurrent(6);
    GhostSwingBusManager::cvec taskCurrent(6);
    GhostSwingBusManager::cvec phaseVoltages(6);

    const double voltage = Vprev;

    phaseVoltages[3] = std::complex<double>(voltage * localBaseVoltage * 1000.0, 0);
    phaseVoltages[4] = phaseVoltages[3] * ROT_NEGATIVE_120;
    phaseVoltages[5] = phaseVoltages[3] * ROT_POSITIVE_120;

    const double voltageRatio = (voltage + spread) / voltage;
    phaseVoltages[0] = phaseVoltages[3] * voltageRatio;
    phaseVoltages[1] = phaseVoltages[4] * voltageRatio;
    phaseVoltages[2] = phaseVoltages[5] * voltageRatio;

    // get the current in a blocking call;
    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        bool firstResponse = true;
        for (auto& tid : task_id) {
            gsm->getCurrent(tid, taskCurrent);
            if (firstResponse) {
                totalCurrent = taskCurrent;
                firstResponse = false;
            } else {
                for (size_t pp = 0; pp < taskCurrent.size(); pp += 3) {
                    totalCurrent[pp] += taskCurrent[pp];
                    totalCurrent[pp + 1] += taskCurrent[pp + 1];
                    totalCurrent[pp + 2] += taskCurrent[pp + 2];
                }
            }
        }
    }
    opFlags.reset(WAITING_FLAG);
#if CONJUGATE
    const std::complex<double> complexPower1 = phaseVoltages[0] * conj(totalCurrent[0]) +
        phaseVoltages[1] * conj(totalCurrent[1]) + phaseVoltages[2] * conj(totalCurrent[2]);
    const std::complex<double> complexPower2 = phaseVoltages[3] * conj(totalCurrent[3]) +
        phaseVoltages[4] * conj(totalCurrent[4]) + phaseVoltages[5] * conj(totalCurrent[5]);
#else
    std::complex<double> complexPower1 = phaseVoltages[0] * totalCurrent[0] +
        phaseVoltages[1] * totalCurrent[1] + phaseVoltages[2] * totalCurrent[2];
    std::complex<double> complexPower2 = phaseVoltages[3] * totalCurrent[3] +
        phaseVoltages[4] * totalCurrent[4] + phaseVoltages[5] * totalCurrent[5];
#endif
    const double scale = m_mult / (systemBasePower * 1000000.0);
    double realPower1 = complexPower1.real() * scale;  // basePower is MW
    const double realPower2 = complexPower2.real() * scale;  // basePower is MW
    const double reactivePower1 = complexPower1.imag() * scale;  // basePower is MW
    const double reactivePower2 = complexPower2.imag() * scale;  // basePower is MW

    const double voltage2 =
        voltage;  // localBaseVoltage is in KV  we ignore the angle since it shouldn't matter
    const double voltage1 = voltage + spread;

    std::vector<double> retP(4);
    retP[2] = (realPower2 - realPower1) / (voltage2 - voltage1);
    retP[3] = (reactivePower2 - reactivePower1) / (voltage2 - voltage1);
    retP[0] = realPower1 - (voltage1 * retP[2]);
    retP[1] = reactivePower1 - (voltage1 * retP[3]);

#ifdef SGS_DEBUG
    std::cout << "SGS : GridLabDLoad::run2GridLabB P = " << retP[0] << " [1] = " << retP[1] << '\n';
#endif

    if (unbalancedAlert) {
#if CONJUGATE
        realPower1 = (phaseVoltages[0] * conj(totalCurrent[0])).real();
#else
        realPower1 = (phaseVoltages[0] * totalCurrent[0]).real();
#endif
        if (((realPower1 / complexPower1.real()) > (1.1 / 3.0)) ||
            ((realPower1 / complexPower1.real()) < (0.9 / 3.0))) {
            alert(this, UNBALANCED_LOAD_ALERT);
        }
    }
    return retP;
}

void GridLabDLoad::run3GridLabA(CoreTime time, const IOdata& inputs)
{
    assert(!opFlags[WAITING_FLAG]);  // this should not happen;
    logging::trace(this, "calling gridLab-d load 3A");

    GhostSwingBusManager::cvec phaseVoltages(9);
    auto elapsedTime = time - m_lastCallTime;
    decltype(elapsedTime.seconds()) tInt = 0;
    // get the right timer interval
    if (elapsedTime > timeOneSecond) {
        tInt = elapsedTime.seconds();
        m_lastCallTime += static_cast<double>(tInt);
    }

    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    Vprev = inputs[VOLTAGE_IN_LOCATION];
    Thprev = inputs[ANGLE_IN_LOCATION];

    // send the current voltage as the last in the series
    phaseVoltages[6] = std::complex<double>(
        voltage * localBaseVoltage * 1000.0,
        0);  // localBaseVoltage is in KV  we ignore the angle since it shouldn't matter
    phaseVoltages[7] = phaseVoltages[6] * ROT_NEGATIVE_120;
    phaseVoltages[8] = phaseVoltages[6] * ROT_POSITIVE_120;

    double voltageRatio = (voltage + spread) / voltage;
    phaseVoltages[0] = phaseVoltages[6] * voltageRatio;
    phaseVoltages[1] = phaseVoltages[7] * voltageRatio;
    phaseVoltages[2] = phaseVoltages[8] * voltageRatio;
    voltageRatio = (voltage - spread) / voltage;
    phaseVoltages[3] = phaseVoltages[6] * voltageRatio;
    phaseVoltages[4] = phaseVoltages[7] * voltageRatio;
    phaseVoltages[5] = phaseVoltages[8] * voltageRatio;

    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        for (size_t kk = 0; kk < task_id.size(); ++kk) {
            gsm->sendVoltageStep(task_id[kk], phaseVoltages, static_cast<unsigned int>(tInt));
            if (opFlags[DUAL_MODE_FLAG]) {
                if (opFlags[DYN_INITIALIZED]) {
                    (void)kk;  // ignore for loop conversion suggestion
                    // GhostSwingBusManager::instance ()->sendVoltageStep (forward_task_id[kk],
                    // Vg, tInt);
                }
            }
        }
        opFlags.set(WAITING_FLAG);
    }
}

std::vector<double> GridLabDLoad::run3GridLabB(bool unbalancedAlert)
{
    assert(opFlags[WAITING_FLAG]);  // this should not happen;

    logging::trace(this, "calling gridLab-d load 3B");
    GhostSwingBusManager::cvec totalCurrent(9);
    GhostSwingBusManager::cvec taskCurrent(9);
    GhostSwingBusManager::cvec phaseVoltages(9);
    double realPower1;
    const double voltage = Vprev;
    phaseVoltages[6] = std::complex<double>(
        voltage * localBaseVoltage * 1000.0,
        0);  // localBaseVoltage is in KV  we ignore the angle since it shouldn't matter
    phaseVoltages[7] = phaseVoltages[6] * ROT_NEGATIVE_120;
    phaseVoltages[8] = phaseVoltages[6] * ROT_POSITIVE_120;

    double voltageRatio = (voltage + spread) / voltage;
    phaseVoltages[0] = phaseVoltages[6] * voltageRatio;
    phaseVoltages[1] = phaseVoltages[7] * voltageRatio;
    phaseVoltages[2] = phaseVoltages[8] * voltageRatio;
    voltageRatio = (voltage - spread) / voltage;
    phaseVoltages[3] = phaseVoltages[6] * voltageRatio;
    phaseVoltages[4] = phaseVoltages[7] * voltageRatio;
    phaseVoltages[5] = phaseVoltages[8] * voltageRatio;

    // get the current in a blocking call;
    auto gsm = GhostSwingBusManager::instance();
    if (gsm) {
        bool firstResponse = true;
        for (auto& tid : task_id) {
            gsm->getCurrent(tid, taskCurrent);
            if (firstResponse) {
                totalCurrent = taskCurrent;
                firstResponse = false;
            } else {
                for (size_t pp = 0; pp < taskCurrent.size(); pp += 3) {
                    totalCurrent[pp] += taskCurrent[pp];
                    totalCurrent[pp + 1] += taskCurrent[pp + 1];
                    totalCurrent[pp + 2] += taskCurrent[pp + 2];
                }
            }
        }
    }
    opFlags.reset(WAITING_FLAG);

#if CONJUGATE
    const std::complex<double> complexPower1 = phaseVoltages[0] * conj(totalCurrent[0]) +
        phaseVoltages[1] * conj(totalCurrent[1]) + phaseVoltages[2] * conj(totalCurrent[2]);
    const std::complex<double> complexPower2 = phaseVoltages[3] * conj(totalCurrent[3]) +
        phaseVoltages[4] * conj(totalCurrent[4]) + phaseVoltages[5] * conj(totalCurrent[5]);
    const std::complex<double> complexPower3 = phaseVoltages[6] * conj(totalCurrent[6]) +
        phaseVoltages[7] * conj(totalCurrent[7]) + phaseVoltages[8] * conj(totalCurrent[8]);
#else
    std::complex<double> complexPower1 = phaseVoltages[0] * totalCurrent[0] +
        phaseVoltages[1] * totalCurrent[1] + phaseVoltages[2] * totalCurrent[2];
    std::complex<double> complexPower2 = phaseVoltages[3] * totalCurrent[3] +
        phaseVoltages[4] * totalCurrent[4] + phaseVoltages[5] * totalCurrent[5];
    std::complex<double> complexPower3 = phaseVoltages[6] * totalCurrent[6] +
        phaseVoltages[7] * totalCurrent[7] + phaseVoltages[8] * totalCurrent[8];
#endif

    if (unbalancedAlert) {
#if CONJUGATE
        realPower1 = (phaseVoltages[0] * conj(totalCurrent[0])).real();
#else
        realPower1 = (phaseVoltages[0] * totalCurrent[0]).real();
#endif

        if (((realPower1 / complexPower1.real()) > (1.05 / 3.0)) ||
            ((realPower1 / complexPower1.real()) < (0.95 / 3.0))) {
            alert(this, UNBALANCED_LOAD_ALERT);
        }
    }
    const double scale = m_mult / (systemBasePower * 1000000.0);
    realPower1 = complexPower1.real() * scale;  // basePower is MW
    const double realPower2 = complexPower2.real() * scale;  // basePower is MW
    const double realPower3 = complexPower3.real() * scale;  // basePower is MW
    const double reactivePower1 = complexPower1.imag() * scale;  // basePower is MW
    const double reactivePower2 = complexPower2.imag() * scale;  // basePower is MW
    const double reactivePower3 = complexPower3.imag() * scale;  // basePower is MW

    const double voltage3 = voltage;
    const double voltage1 = voltage + spread;
    const double voltage2 = voltage - spread;

    std::vector<double> retP(6);
    double quadraticFitTerm;

    const double voltageSquared1 = voltage1 * voltage1;
    const double voltageSquared2 = voltage2 * voltage2;
    const double voltageSquared3 = voltage3 * voltage3;
    // do a check for linearity

    /*
P = LV[0];
Q = LV[1];
Ip = LV[2];
Iq = LV[3];
Yp = LV[4];
Yq = LV[5];
*/

    double firstFitTerm = (realPower2 - realPower1) / (voltage2 - voltage1);
    double secondFitTerm = (realPower3 - realPower1) / (voltage3 - voltage1);
    if ((opFlags[LINEARIZE_TRIPLE]) ||
        (std::abs(firstFitTerm - secondFitTerm) < 0.0001))  // we are pretty well linear here
    {
        retP[4] = 0;
        retP[0] = realPower1 - (voltage1 * (firstFitTerm + secondFitTerm) / 2);
        retP[2] = (firstFitTerm + secondFitTerm) / 2.0;
    } else {
        quadraticFitTerm = (((voltage2 - voltage1) * (realPower3 - realPower1)) +
                            ((voltage1 - voltage3) * (realPower2 - realPower1))) /
            (((voltage1 - voltage3) * (voltageSquared2 - voltageSquared1)) +
             ((voltageSquared1 - voltageSquared3) * (voltage1 - voltage2)));
        secondFitTerm = (realPower2 - realPower1 + (voltageSquared1 * quadraticFitTerm) -
                         (voltageSquared2 * quadraticFitTerm)) /
            (voltage2 - voltage1);
        firstFitTerm =
            realPower1 - (voltage1 * secondFitTerm) - (voltageSquared1 * quadraticFitTerm);

        retP[0] = firstFitTerm;
        retP[2] = secondFitTerm;
        retP[4] = quadraticFitTerm;
    }

    firstFitTerm = (reactivePower2 - reactivePower1) / (voltage2 - voltage1);
    secondFitTerm = (reactivePower3 - reactivePower1) / (voltage3 - voltage1);
    if ((opFlags[LINEARIZE_TRIPLE]) ||
        (std::abs(firstFitTerm - secondFitTerm) < 0.0001))  // we are pretty well linear here
    {
        retP[1] = reactivePower1 - (voltage1 * (firstFitTerm + secondFitTerm) / 2);
        retP[3] = (firstFitTerm + secondFitTerm) / 2.0;
        retP[5] = 0;
    } else {
        quadraticFitTerm = (((voltage2 - voltage1) * (reactivePower3 - reactivePower1)) +
                            ((voltage1 - voltage3) * (reactivePower2 - reactivePower1))) /
            (((voltage1 - voltage3) * (voltageSquared2 - voltageSquared1)) +
             ((voltageSquared1 - voltageSquared3) * (voltage1 - voltage2)));
        secondFitTerm = (reactivePower2 - reactivePower1 + (voltageSquared1 * quadraticFitTerm) -
                         (voltageSquared2 * quadraticFitTerm)) /
            (voltage2 - voltage1);
        firstFitTerm =
            reactivePower1 - (voltage1 * secondFitTerm) - (voltageSquared1 * quadraticFitTerm);

        retP[1] = firstFitTerm;
        retP[3] = secondFitTerm;
        retP[5] = quadraticFitTerm;
    }

#ifdef SGS_DEBUG
    std::cout << "SGS : GridLabDLoad::run3GridLabB systemBasePower = " << systemBasePower << '\n';

    std::cout << "SGS : gridlabDLaod::run3GridLabB V1 = " << voltage1 << " V2 = " << voltage2
              << " V3 = " << voltage3 << '\n';

    std::cout << "SGS : gridlabDLaod::run3GridLabB Vg[0] = " << phaseVoltages[0]
              << " Vg[1] = " << phaseVoltages[1] << " Vg[2] = " << phaseVoltages[2] << '\n';
    std::cout << "SGS : gridlabDLaod::run3GridLabB Ig[0] = " << totalCurrent[0]
              << " Ig[1] = " << totalCurrent[1] << " Ig[2] = " << totalCurrent[2] << '\n';

    std::cout << "SGS : GridLabDLoad::run3GridLabB P1 = " << realPower1
              << " Q1 = " << reactivePower1 << " P2 = " << realPower2 << " Q2 = " << reactivePower2
              << " P3 = " << realPower3 << " Q3 = " << reactivePower3 << '\n';

    std::cout << "SGS : GridLabDLoad::run3GridLabB retP[0] = " << retP[0] << " [1] = " << retP[1]
              << " [2] = " << retP[2] << " [3] = " << retP[3] << " [4] = " << retP[4]
              << " [5] = " << retP[5] << '\n';
#endif

    return retP;
}

void GridLabDLoad::set(std::string_view param, std::string_view val)
{
    using gmlc::utilities::convertToLowerCase;
    using gmlc::utilities::numeric_conversion;
    std::string numstr;
    int num;

    if (param.starts_with("file")) {
        num = gmlc::utilities::stringOps::trailingStringInt(param, numstr, -1);
        if (num >= 0) {
            if (std::cmp_greater_equal(num, gridlabDfile.size())) {
                gridlabDfile.resize(num + 1);
                workdir.resize(num + 1);
#ifndef GRIDDYN_ENABLE_MPI
                dummy_load.resize(num + 1);
                dummy_load_forward.resize(num + 1);
#endif
            }
            gridlabDfile[num] = val;
        } else {
            gridlabDfile.emplace_back(val);
            workdir.resize(gridlabDfile.size());
#ifndef GRIDDYN_ENABLE_MPI
            dummy_load.resize(gridlabDfile.size());
            dummy_load_forward.resize(gridlabDfile.size());
#endif
        }
    } else if (param.starts_with("workdir")) {
        numstr = param.substr(7);
        num = numeric_conversion<int>(numstr, -1);
        if (num >= 0) {
            if (std::cmp_greater_equal(num, gridlabDfile.size())) {
                gridlabDfile.resize(num + 1);
                workdir.resize(num + 1);
#ifndef GRIDDYN_ENABLE_MPI
                dummy_load.resize(num + 1);
                dummy_load_forward.resize(num + 1);
#endif
            }
            workdir[num] = val;
        } else {
            for (auto& directory : workdir) {
                if (directory.empty()) {
                    directory = val;
                }
            }
        }
    } else if (param == "detail") {
        auto setting = convertToLowerCase(val);
        if ((setting == "triple") || (setting == "high") || (setting == "zip") ||
            (setting == "3")) {
            cDetail = CouplingDetail::triple;
        } else if ((setting == "lineartriple") || (setting == "linear3")) {
            cDetail = CouplingDetail::triple;
            opFlags.set(LINEARIZE_TRIPLE);
        } else if ((setting == "single") || (setting == "low") || (setting == "constant") ||
                   (setting == "1")) {
            cDetail = CouplingDetail::single;
        } else if ((setting == "double") || (setting == "vdep") || (setting == "linear") ||
                   (setting == "2")) {
            cDetail = CouplingDetail::VDep;
        }
    } else if ((param == "mode") || (param == "coupling") || (param == "dyncoupling")) {
        auto setting = convertToLowerCase(val);
        if (setting == "none") {
            dynCoupling = CouplingMode::none;
        } else if ((setting == "interval") || (setting == "periodic")) {
            dynCoupling = CouplingMode::interval;
        } else if (setting == "trigger") {
            dynCoupling = CouplingMode::trigger;
        } else if (setting == "full") {
            dynCoupling = CouplingMode::full;
        }
    } else if ((param == "pflow") || (param == "pflowcoupling")) {
        auto setting = convertToLowerCase(val);
        if (setting == "none") {
            pFlowCoupling = CouplingMode::none;
        } else if ((setting == "interval") || (setting == "periodic")) {
            pFlowCoupling = CouplingMode::interval;
        } else if (setting == "trigger") {
            pFlowCoupling = CouplingMode::trigger;
        } else if (setting == "full") {
            pFlowCoupling = CouplingMode::full;
        }
    } else {
        ZipLoad::set(param, val);
    }
}

void GridLabDLoad::set(std::string_view param, double val, units::unit unitType)
{
    if (isSetHandled(GridLabDLoad::getModelDescription().trySet(*this, param, val, unitType))) {
        return;
    }
    // TODO(phlpt): Convert some of these to a setFlags function.
    if (param == "detail") {
        if (val <= 1.5) {
            cDetail = CouplingDetail::single;
        } else if (val < 2.25) {
            cDetail = CouplingDetail::VDep;
        } else if (val < 2.75) {
            cDetail = CouplingDetail::triple;
            opFlags.set(LINEARIZE_TRIPLE);
        } else if (val >= 2.75) {
            cDetail = CouplingDetail::triple;
        }
    } else {
        ZipLoad::set(param, val, unitType);
    }
}

// return D[0]=dP/dV D[1]=dP/dtheta,D[2]=dQ/dV,D[3]=dQ/dtheta

void GridLabDLoad::rootTest(const IOdata& inputs,
                            const StateData& /*sD*/,
                            double roots[],
                            const SolverMode& sMode)
{
    const int rootOffset = offsets.getRootOffset(sMode);
    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    roots[rootOffset] = (spread * triggerBound) - std::abs(voltage - Vprev);

    // printf("time=%f root =%12.10f\n", time,roots[rootOffset]);
}

void GridLabDLoad::rootTrigger(CoreTime time,
                               const IOdata& /*inputs*/,
                               const std::vector<int>& rootMask,
                               const SolverMode& sMode)
{
    const int rootOffset = offsets.getRootOffset(sMode);
    if (rootMask[rootOffset] != 0) {
        updateA(time);
        updateB();
    }
}

ChangeCode GridLabDLoad::rootCheck(const IOdata& inputs,
                                   const StateData& stateData,
                                   const SolverMode& /*sMode*/,
                                   CheckLevel /*level*/)
{
    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    if (std::abs(voltage - Vprev) > spread * triggerBound) {
        updateA((stateData.empty()) ? (stateData.time) : prevTime);
        updateB();
        return ChangeCode::PARAMETER_CHANGE;
    }
    return ChangeCode::NO_CHANGE;
}

int GridLabDLoad::mpiCount() const
{
    int cnt = 0;
    if (opFlags[DUAL_MODE_FLAG]) {
        for (const auto& gfl : gridlabDfile) {
            if (!gfl.empty()) {
                cnt += 2;
            }
        }
    } else {
        for (const auto& gfl : gridlabDfile) {
            if (!gfl.empty()) {
                cnt += 1;
            }
        }
    }
    return cnt;
}

#ifndef GRIDDYN_ENABLE_MPI
void GridLabDLoad::runDummyLoad(index_t loadIndex,
                                VoltageMessage* voltageMessage,
                                CurrentMessage* currentMessage)
{
    for (int sampleIndex = 0; sampleIndex < voltageMessage->numThreePhaseVoltage; sampleIndex++) {
        const auto vtest = std::hypot(voltageMessage->voltage[sampleIndex].real[0],
                                      voltageMessage->voltage[sampleIndex].imag[0]);

        const auto realPower =
            dummy_load[loadIndex]->getRealPower({vtest / localBaseVoltage * 0.001},
                                                emptyStateData,
                                                cLocalSolverMode);
        const auto reactivePower =
            dummy_load[loadIndex]->getReactivePower({vtest / localBaseVoltage * 0.001},
                                                    emptyStateData,
                                                    cLocalSolverMode);
        const auto vcom = std::complex<double>(vtest, 0);
        const auto power = std::complex<double>(realPower, reactivePower) / 3.0;
        const auto ctest = power * (dummy_load[loadIndex]->get("basepower")) * 1000000.0 / vcom;
        for (int pp = 0; pp < 3; pp++) {
            const auto phaseCurrent = ctest * vcom /
                std::complex<double>(voltageMessage->voltage[sampleIndex].real[pp],
                                     voltageMessage->voltage[sampleIndex].imag[pp]);
            currentMessage->current[sampleIndex].real[pp] = phaseCurrent.real();
#    if CONJUGATE
            currentMessage->current[sampleIndex].imag[pp] = -phaseCurrent.imag();
#    else
            currentMessage->current[sampleIndex].imag[pp] = phaseCurrent.imag();
#    endif
        }
    }
    currentMessage->numThreePhaseCurrent = voltageMessage->numThreePhaseVoltage;
}

void GridLabDLoad::runDummyLoadForward(index_t loadIndex,
                                       VoltageMessage* voltageMessage,
                                       CurrentMessage* currentMessage)
{
    for (int sampleIndex = 0; sampleIndex < voltageMessage->numThreePhaseVoltage; sampleIndex++) {
        const auto vtest = std::hypot(voltageMessage->voltage[sampleIndex].real[0],
                                      voltageMessage->voltage[sampleIndex].imag[0]);

        const auto realPower =
            dummy_load_forward[loadIndex]->getRealPower({vtest / localBaseVoltage / 1000},
                                                        emptyStateData,
                                                        cLocalSolverMode);
        const auto reactivePower =
            dummy_load_forward[loadIndex]->getReactivePower({vtest / localBaseVoltage / 1000},
                                                            emptyStateData,
                                                            cLocalSolverMode);
        const auto vcom = std::complex<double>(vtest, 0);
        const auto power = std::complex<double>(realPower, reactivePower) / 3.0;
        const auto ctest =
            power * (dummy_load_forward[loadIndex]->get("basepower")) * 1000000.0 / vcom;
        for (int pp = 0; pp < 3; pp++) {
            const auto phaseCurrent = ctest * vcom /
                std::complex<double>(voltageMessage->voltage[sampleIndex].real[pp],
                                     voltageMessage->voltage[sampleIndex].imag[pp]);
            currentMessage->current[sampleIndex].real[pp] = phaseCurrent.real();
#    if CONJUGATE
            currentMessage->current[sampleIndex].imag[pp] = -phaseCurrent.imag();
#    else
            currentMessage->current[sampleIndex].imag[pp] = phaseCurrent.imag();
#    endif
        }
    }
    currentMessage->numThreePhaseCurrent = voltageMessage->numThreePhaseVoltage;
}
#endif  // GRIDDYN_ENABLE_MPI

}  // namespace griddyn::loads
