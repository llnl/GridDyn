/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "fileInput.h"
#include "gmlc/utilities/string_viewConversion.h"
#include "griddyn/GridBus.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/Link.h"
#include "griddyn/events/Event.h"
#include "griddyn/exciters/ExciterDC1A.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/genmodels/GenModel4.h"
#include "griddyn/governors/GovernorIeeeSimple.h"
#include "griddyn/loads/ZipLoad.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn {
using gmlc::utilities::numeric_conversion;
using gmlc::utilities::string_viewOps::delimiter_compression;
using gmlc::utilities::string_viewOps::split;
using gmlc::utilities::string_viewOps::trimString;
using std::string_view;
using units::deg;
using units::MVAR;
using units::MW;

/// Owned temporary generator records in MatDyn source row order.
using MatDynGenerators = std::vector<std::unique_ptr<DynamicGenerator>>;

static void loadGenDynArray(const mArray& genData, MatDynGenerators& genList);
static void loadGenExcArray(const mArray& excData, const MatDynGenerators& genList);
static void loadGenGovArray(const mArray& govData, const std::vector<Generator*>& genList);

static DynamicGenerator* findMatDynGenerator(const MatDynGenerators& genList, double value)
{
    const auto number = exactInteger<std::size_t>(value);
    if (!number || number.value == 0 || number.value > genList.size()) {
        return nullptr;
    }
    // The source generator indices are one-based row numbers.
    return genList[number.value - 1].get();
}

static auto matDynHeader(string_view fileView)
{
    const auto open = fileView.find('[');
    const auto close = fileView.find(']', open);
    const auto fields =
        close == string_view::npos ? string_view{} : fileView.substr(open + 1, close - open - 1);
    return std::pair{split(fields, "\t ,", delimiter_compression::on), close};
}

static size_t findMatlabAssignment(string_view fileView, string_view variable, size_t start)
{
    while (start < fileView.size()) {
        const auto lineEnd = fileView.find('\n', start);
        const auto line = fileView.substr(start, lineEnd - start);
        const auto nameStart = line.find_first_not_of(" \t\r");
        if (nameStart != string_view::npos && line.substr(nameStart).starts_with(variable)) {
            const auto rest = line.substr(nameStart + variable.size());
            const auto equalsOffset = rest.find_first_not_of(" \t");
            if (equalsOffset != string_view::npos && rest[equalsOffset] == '=') {
                return start + nameStart + variable.size() + equalsOffset;
            }
        }
        if (lineEnd == string_view::npos) {
            break;
        }
        start = lineEnd + 1;
    }
    return string_view::npos;
}

void loadMatDyn(CoreObject* parentObject,
                const std::string& fileText,
                const BasicReaderInfo& /*bri*/)
{
    const string_view fileView = fileText;
    const auto header = matDynHeader(fileView);
    const auto& tokens = header.first;
    const auto dataIndex = header.second;
    if (tokens.size() < 6) {
        std::cerr << "Incomplete MatDyn model header\n";
        return;
    }
    mArray matrixData;

    MatDynGenerators genList;
    const auto setScalar = [fileView, dataIndex, parentObject](string_view variable,
                                                               string_view parameter) {
        const auto equals = findMatlabAssignment(fileView, variable, dataIndex);
        if (equals != string_view::npos) {
            const auto end = fileView.find_first_of(";\n", equals);
            auto token = fileView.substr(equals + 1, end - equals - 1);
            trimString(token);
            parentObject->set(parameter, numeric_conversion(token, kNullVal));
        }
    };
    setScalar(tokens[3], "basefreq");
    setScalar(tokens[4], "timestep");
    setScalar(tokens[5], "timestop");

    auto position = findMatlabAssignment(fileView, tokens[0], dataIndex);  // gen
    if (position != string_view::npos) {
        readMatlabArray(fileText, position + 1, matrixData);
        loadGenDynArray(matrixData, genList);
    }

    constexpr MatlabArrayOptions generatorColumn{.strictColumnCount = 1};
    position = findMatlabAssignment(fileView, tokens[1], dataIndex);  // exc
    if (position != string_view::npos) {
        readMatlabArray(fileText, position + 1, matrixData, generatorColumn);
        loadGenExcArray(matrixData, genList);
    }

    std::vector<Generator*> governedGenerators;
    governedGenerators.reserve(genList.size());
    index_t generatorIndex = 0;
    for (const auto& nextGenerator : genList) {
        auto* gen = static_cast<Generator*>(parentObject->findByUserID("gen", ++generatorIndex));
        if (gen == nullptr) {
            std::cout
                << "the number of generators does not match the matdyn file please run with matching "
                   "matpower file first\n";
            return;
        }
        // Transfer the temporary components to the matching network generator.
        const auto transferSubObject = [gen, &nextGenerator](std::string_view objectName) {
            auto* subObject = nextGenerator->find(objectName);
            if (subObject != nullptr) {
                gen->add(subObject);
                nextGenerator->remove(subObject);
                return true;
            }
            return false;
        };
        transferSubObject("exciter");
        transferSubObject("genmodel");
        governedGenerators.push_back(transferSubObject("governor") ? gen : nullptr);
    }

    position = findMatlabAssignment(fileView, tokens[2], dataIndex);  // gov
    if (position != string_view::npos) {
        readMatlabArray(fileText, position + 1, matrixData, generatorColumn);
        loadGenGovArray(matrixData, governedGenerators);
    }
    // lastly all the loads need to be autoconverted
    const auto loadCount = parentObject->getInt("loadcount");
    for (index_t loadIndex = 1; loadIndex <= loadCount; loadIndex++) {
        if (auto* load = dynamic_cast<ZipLoad*>(parentObject->findByUserID("load", loadIndex))) {
            load->set("converttoimpedance", 1);
        }
    }
}

static void loadGenDynArray(const mArray& genData, MatDynGenerators& genList)
{
    Exciter* exc;
    GenModel* genModel;

    /*[genmodel excmodel govmodel H D xd xq xd_tr xq_tr Td_tr Tq_tr]*/
    for (const auto& genLine : genData) {
        auto& gen = genList.emplace_back(std::make_unique<DynamicGenerator>());
        if (genLine.size() < 3) {
            std::cerr << "Incomplete MatDyn generator record\n";
            continue;
        }
        switch (truncateToInteger<int>(genLine[0]).valueOr(0)) {
            case 1:  // classical model
                if (genLine.size() < 7) {
                    std::cerr << "Incomplete MatDyn classical generator record\n";
                    break;
                }
                genModel = new genmodels::GenModelClassical();
                genModel->set("h", genLine[3]);
                genModel->set("d", genLine[4]);
                genModel->set("x", genLine[5]);
                genModel->set("xdp", genLine[6]);
                gen->add(genModel);
                break;
            case 2:  // fourth order model
                if (genLine.size() < 11) {
                    std::cerr << "Incomplete MatDyn fourth-order generator record\n";
                    break;
                }
                genModel = new genmodels::GenModel4();
                genModel->set("h", genLine[3]);
                genModel->set("d", genLine[4]);
                genModel->set("xd", genLine[5]);
                genModel->set("xq", genLine[6]);
                genModel->set("xdp", genLine[7]);
                genModel->set("xqp", genLine[8]);
                genModel->set("tdop", genLine[9]);
                genModel->set("tqop", genLine[10]);
                gen->add(genModel);
                break;
            default:
                std::cout << "unknown genmodel code in gen matrix\n";
                break;
        }
        // now run through the different exciter models
        switch (truncateToInteger<int>(genLine[1]).valueOr(0))  // switch on exciter model
        {
            case 1:  // constant excitation means no exciter
                break;
            case 2:  // DC1A exciter
                exc = new exciters::ExciterDC1A();
                gen->add(exc);
                break;
            case 3:  // AC4A exciter  NOT IMPLEMENTED YET
            default:
                std::cout << "unknown exciter code in gen matrix\n";
                break;
        }
        // now run through the different governor models
        switch (truncateToInteger<int>(genLine[2]).valueOr(0))  // switch on governor model
        {
            case 1:  // constant mechanical power
                break;
            case 2:
                gen->add(new governors::GovernorIeeeSimple());
                break;
            default:
                std::cout << "unknown governor code in gen matrix\n";
                break;
        }
    }
}

/*
1 gen, number of the generator
2 Ka, amplifier gain
3 Ta, amplifier time constant
4 Ke, exciter gain
5 Te, exciter time constant
6 Kf , stabilizer gain
7 Tf , stabilizer time constant
8 Aex, parameter saturation function
9 Bex, parameter saturation function
10 Urmin, lower voltage limit
11 Urmax, upper voltage limit
*/
static void loadGenExcArray(const mArray& excData, const MatDynGenerators& genList)
{
    for (const auto& excLine : excData) {
        if (excLine.size() < 11) {
            std::cerr << "Incomplete MatDyn exciter record\n";
            continue;
        }
        const auto* gen = findMatDynGenerator(genList, excLine[0]);
        auto* exc = gen != nullptr ? dynamic_cast<Exciter*>(gen->find("exciter")) : nullptr;
        if (exc == nullptr) {
            continue;
        }
        // this means it is the DC1A exciter
        exc->set("ka", excLine[1]);
        exc->set("ta", excLine[2]);
        exc->set("ke", excLine[3]);
        exc->set("te", excLine[4]);
        exc->set("kf", excLine[5]);
        exc->set("tf", excLine[6]);
        exc->set("aex", excLine[7]);
        exc->set("bex", excLine[8]);
        exc->set("urmin", excLine[9]);
        exc->set("urmax", excLine[10]);
    }
}
/*
1 gen, number of the generator
2 K, droop
3 T1, time constant
4 T2, time constant
5 T3, servo motor time constant
6 Pup, upper ramp limit
7 Pdown, lower ramp limit
8 Pmax, maximal turbine output
9 Pmin, minimal turbine output
*/
static void loadGenGovArray(const mArray& govData, const std::vector<Generator*>& genList)
{
    for (const auto& govLine : govData) {
        if (govLine.size() < 9) {
            std::cerr << "Incomplete MatDyn governor record\n";
            continue;
        }
        const auto number = exactInteger<std::size_t>(govLine[0]);
        if (!number || number.value == 0 || number.value > genList.size()) {
            continue;
        }
        auto* gen = genList[number.value - 1];
        if (gen == nullptr) {
            continue;
        }
        auto* gov = static_cast<governors::GovernorIeeeSimple*>(gen->find("governor"));

        if (!std::isfinite(govLine[2]) || govLine[2] <= 0.0 || !std::isfinite(govLine[4]) ||
            govLine[4] <= 0.0) {
            throw InvalidParameterValue("MatDyn governor T1 and T3 must be positive and finite");
        }
        const double pMax = govLine[7];
        const double pMin = govLine[8];
        if (!std::isfinite(pMax) || !std::isfinite(pMin) || pMin > pMax) {
            throw InvalidParameterValue("MatDyn governor power limits");
        }
        const double caseBase = gen->basePower();
        const double machineBase = gen->get("mbase", MVAR);
        if (!(std::isfinite(caseBase) && caseBase > 0.0 && std::isfinite(machineBase) &&
              machineBase > 0.0)) {
            throw InvalidParameterValue("MatDyn governor power base");
        }
        // MatDyn initializes mechanical power on MATPOWER's case base. GridDyn's
        // governor states and their derivatives use the attached machine's base.
        const double toMachineBase = caseBase / machineBase;
        gov->setRampLimits(govLine[6] * toMachineBase, govLine[5] * toMachineBase);
        gov->set("basepower", machineBase, MW);
        gov->set("k", govLine[1]);
        gov->set("t1", govLine[2]);
        gov->set("t2", govLine[3]);
        gov->set("t3", govLine[4]);
        // The generator stores these limits on the case base and forwards them to the governor.
        gen->set("pmax", pMax, units::puMW);
        gen->set("pmin", pMin, units::puMW);
    }
}

// read matdyn Event files
void loadMatDynEvent(CoreObject* parentObject,
                     const std::string& fileText,
                     const BasicReaderInfo& /*bri*/)
{
    auto* gds = dynamic_cast<GridSimulation*>(parentObject->getRoot());
    if (gds == nullptr) {  // can't make events if we don't have access to the simulation
        return;
    }
    const auto tokens = matDynHeader(fileText).first;
    if (tokens.size() < 3) {
        std::cerr << "Incomplete MatDyn event header\n";
        return;
    }

    mArray matrixData;
    constexpr MatlabArrayOptions targetColumn{.firstStrictColumn = 1, .strictColumnCount = 1};
    if (readMatlabArray(std::string{tokens[1]}, fileText, matrixData, targetColumn)) {
        for (const auto& eventSpec : matrixData) {
            if (eventSpec.size() < 4) {
                std::cerr << "Incomplete MatDyn bus event record\n";
                continue;
            }
            const auto busNumber = exactInteger<index_t>(eventSpec[1]);
            auto* bus = busNumber && busNumber.value >= 0 ?
                dynamic_cast<GridBus*>(parentObject->findByUserID("bus", busNumber.value)) :
                nullptr;
            if (bus == nullptr) {
                std::cerr << "Invalid bus reference in MatDyn event\n";
                continue;
            }
            auto evnt = std::make_shared<Event>(eventSpec[0]);
            auto* load = bus->getLoad();
            if (load == nullptr) {
                load = new ZipLoad();
                bus->add(load);
            }
            switch (truncateToInteger<int>(eventSpec[2]).valueOr(0)) {
                case 3:  // P
                    evnt->setTarget(load, "p");
                    evnt->setValue(eventSpec[3], MW);
                    break;
                case 4:  // Q
                    evnt->setTarget(load, "q");
                    evnt->setValue(eventSpec[3], MVAR);
                    break;
                case 5:  // GS
                    evnt->setTarget(load, "yp");
                    evnt->setValue(eventSpec[3], MW);
                    break;
                case 6:  // BS
                    evnt->setTarget(load, "yq");
                    evnt->setValue(-eventSpec[3], MW);
                    break;
                default:
                    break;
            }
            gds->add(std::move(evnt));
        }
    }

    if (readMatlabArray(std::string{tokens[2]}, fileText, matrixData, targetColumn)) {
        for (const auto& lineChange : matrixData) {
            if (lineChange.size() < 4) {
                std::cerr << "Incomplete MatDyn line event record\n";
                continue;
            }
            const auto linkNumber = exactInteger<index_t>(lineChange[1]);
            auto* linkObject = linkNumber && linkNumber.value >= 0 ?
                dynamic_cast<Link*>(parentObject->findByUserID("link", linkNumber.value)) :
                nullptr;
            if (linkObject == nullptr) {
                std::cerr << "Invalid link reference in MatDyn event\n";
                continue;
            }
            auto evnt = std::make_shared<Event>(lineChange[0]);
            switch (truncateToInteger<int>(lineChange[2]).valueOr(0)) {
                case 3:  // r
                    evnt->setTarget(linkObject, "r");
                    evnt->setValue(lineChange[3]);
                    break;
                case 4:  // X
                    evnt->setTarget(linkObject, "x");
                    evnt->setValue(lineChange[3]);
                    break;
                case 5:  // B
                    evnt->setTarget(linkObject, "b");
                    evnt->setValue(lineChange[3], MW);
                    break;
                case 9:  // tap
                    evnt->setTarget(linkObject, "tap");
                    evnt->setValue(lineChange[3]);
                    break;
                case 10:  // BS
                    evnt->setTarget(linkObject, "tapangle");
                    evnt->setValue(lineChange[3], deg);
                    break;
                case 11:  // BS
                    evnt->setTarget(linkObject, "enable");
                    evnt->setValue(lineChange[3]);
                    break;
                default:
                    break;
            }
            gds->add(std::move(evnt));
        }
    }
}

}  // namespace griddyn
