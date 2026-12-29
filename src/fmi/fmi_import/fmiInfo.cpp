/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fmiInfo.h"

#include "formatInterpreters/XmlReaderElement.h"
#include "gmlc/utilities/stringOps.h"
#include "utilities/NumericParser.hpp"
#include <algorithm>
#include <bitset>
#include <map>
#include <memory>
#include <ranges>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using gmlc::utilities::convertToLowerCase;

namespace {
template<class Integer>
Integer readFmiInteger(std::string_view text, std::string_view field, Integer minimum = 0)
{
    const auto number = griddyn::parseIntegerField<Integer>(text);
    if (!number || number.value < minimum) {
        throw std::invalid_argument("Invalid FMI 2 integer in " + std::string(field));
    }
    return number.value;
}
}  // namespace

FmiInfo::FmiInfo() = default;

FmiInfo::FmiInfo(const std::string& xmlFile)
{
    loadFile(xmlFile);
}

FmiUnitMapping FmiInfo::unitMapping(const VariableInformation& variable) const
{
    if (variable.type != FmiVariableType::REAL || variable.index < 0) {
        return {};
    }
    const auto type = std::ranges::find(types, variable.declType, &FmiTypeDefinition::name);
    const bool hasType = type != types.end() && type->type == FmiVariableType::REAL;
    const auto& name = variable.unit.empty() && hasType ? type->unit : variable.unit;
    return resolveFmiUnit(name,
                          variable.relativeQuantity.value_or(hasType && type->relativeQuantity),
                          units);
}

int FmiInfo::loadFile(const std::string& xmlFile)
{
    // Clear the old description even when a subsequent load fails.
    *this = FmiInfo{};
    std::shared_ptr<ReaderElement> readerElementPtr = std::make_shared<XmlReaderElement>(xmlFile);
    if (!readerElementPtr->isValid() || readerElementPtr->getName() != "fmiModelDescription") {
        return invalidDescription;
    }
    const auto version = readerElementPtr->getAttributeText("fmiVersion");
    if (version.empty()) {
        return invalidVersion;
    }
    headerInfo["fmiVersion"] = version;
    headerInfo["fmiversion"] = version;
    // FMI 2 uses ScalarVariable and index-based structure entries. Do not pass
    // descriptions of other versions to that parser.
    if (version != "2.0") {
        return unsupportedVersion;
    }
    fmiVersion = 2.0;
    headerInfo["xmlfile"] = xmlFile;
    headerInfo["xmlfilename"] = xmlFile;

    try {
        loadFmiHeader(readerElementPtr);
        loadUnitInformation(readerElementPtr);
        loadTypeInformation(readerElementPtr);
        loadVariables(readerElementPtr);
        loadStructure(readerElementPtr);
        return 0;
    }
    catch (const std::invalid_argument&) {
        *this = FmiInfo{};
        return invalidDescription;
    }
}

static const std::map<std::string, int>& flagMap()
{
    static const auto* capabilityFlagMap = new std::map<std::string, int>{
        {"modelExchangeCapable", MODEL_EXCHANGE_CAPABLE},
        {"coSimulationCapable", CO_SIMULATION_CAPABLE},
        {"canGetAndSetFMUstate", CAN_GET_AND_SET_FMU_STATE},
        {"providesDirectionalDerivative", PROVIDES_DIRECTIONAL_DERIVATIVE},
        {"canSerializeFMUstate", CAN_SERIALIZE_FMU_STATE},
        {"canGetAndSetFMUstate", CAN_GET_AND_SET_FMU_STATE},
        {"needsExecutionTool", NEEDS_EXECUTION_TOOL},
        {"completedIntegratorStepNotNeeded", COMPLETED_INTEGRATOR_STEP_NOT_NEEDED},
        {"canHandleVariableCommunicationStepSize", CAN_HANDLE_VARIABLE_COMMUNICATION_STEP_SIZE},
        {"canInterpolateInputs", CAN_INTERPOLATE_INPUTS},
        {"canRunAsynchronously", CAN_RUN_ASYNCHRONOUSLY},
        // the FMI 2.0 schema spells this attribute with an extra "u"
        {"canRunAsynchronuously", CAN_RUN_ASYNCHRONOUSLY},
        {"canBeInstantiatedOnlyOncePerProcess", CAN_BE_INSTANTIATED_ONLY_ONCE_PER_PROCESS},
        {"canNotUseMemoryManagementFunctions", CAN_NOT_USE_MEMORY_MANAGEMENT_FUNCTIONS}};
    return *capabilityFlagMap;
}

static void loadFmuFlag(std::bitset<32>& capabilities, const ReaderAttribute& att)
{
    const auto& capabilityFlagMap = flagMap();
    auto fnd = capabilityFlagMap.find(att.getName());
    if (fnd != capabilityFlagMap.end()) {
        capabilities.set(fnd->second, att.getText() == "true" || att.getText() == "1");
    }
}

bool FmiInfo::checkFlag(FmuCapabilityFlags flag) const
{
    return capabilities[flag];
}

bool FmiInfo::checkFlag(FmuCapabilityFlags flag, FmuType interfaceType) const
{
    if (interfaceType == FmuType::MODEL_EXCHANGE) {
        return meCapabilities[flag];
    }
    if (interfaceType == FmuType::COSIMULATION) {
        return csCapabilities[flag];
    }
    return checkFlag(flag);
}

int FmiInfo::getCounts(const std::string& countType) const
{
    int cnt = -1;
    if (countType == "variables") {
        cnt = static_cast<int>(variables.size());
    } else if ((countType == "states") || (countType == "derivatives") || (countType == "state")) {
        cnt = static_cast<int>(states.size());
    } else if ((countType == "units") || (countType == "unit")) {
        cnt = static_cast<int>(units.size());
    } else if ((countType == "parameters") || (countType == "parameter")) {
        cnt = static_cast<int>(parameters.size());
    } else if ((countType == "local") || (countType == "locals")) {
        cnt = static_cast<int>(local.size());
    } else if ((countType == "initialunknowns") || (countType == "unknown")) {
        cnt = static_cast<int>(initUnknown.size());
    } else if ((countType == "outputs") || (countType == "output")) {
        cnt = static_cast<int>(outputs.size());
    } else if ((countType == "inputs") || (countType == "input")) {
        cnt = static_cast<int>(inputs.size());
    } else if (countType == "nonzeros") {
        cnt = static_cast<int>(derivDep.size());
    } else if (countType == "events") {
        cnt = eventIndicators;
    }
    if (cnt == -1) {
        return (-1);
    }
    return cnt;
}

static constexpr char emptyString[] = "";

const std::string& FmiInfo::getString(const std::string& field) const
{
    static const std::string emptyStringValue{emptyString};
    auto fnd = headerInfo.find(field);
    if (fnd != headerInfo.end()) {
        return fnd->second;
    }
    return emptyStringValue;
}

double FmiInfo::getReal(const std::string& field) const
{
    auto fld = convertToLowerCase(field);
    if (fld == "version") {
        return fmiVersion;
    }
    if ((fld == "start") || (fld == "starttime")) {
        return defaultExperiment.startTime;
    }
    if ((fld == "stop") || (fld == "stoptime")) {
        return defaultExperiment.stopTime;
    }
    if ((fld == "step") || (fld == "stepsize")) {
        return defaultExperiment.stepSize;
    }
    if (fld == "tolerance") {
        return defaultExperiment.tolerance;
    }
    return (-1.0e-48);
}

static const VariableInformation& emptyVI()
{
    static const auto* emptyVariableInfo = new VariableInformation{};
    return *emptyVariableInfo;
}

static const FmiVariableSet& emptyVset()
{
    static const auto* emptyVariableSet = new FmiVariableSet{};
    return *emptyVariableSet;
}

const VariableInformation& FmiInfo::getVariableInformation(const std::string& variableName) const
{
    auto variablefind = variableLookup.find(variableName);
    if (variablefind != variableLookup.end()) {
        return variables[variablefind->second];
    }
    return emptyVI();
}

const VariableInformation& FmiInfo::getVariableInformation(unsigned int index) const
{
    if (index < variables.size()) {
        return variables[index];
    }
    return emptyVI();
}

FmiVariableSet FmiInfo::getReferenceSet(const std::vector<std::string>& variableList) const
{
    FmiVariableSet vset;
    for (const auto& vname : variableList) {
        auto vref = getVariableInformation(vname);
        if (vref.index >= 0) {
            vset.push(vref.valueRef);
        }
    }
    return vset;
}

FmiVariableSet FmiInfo::getVariableSet(const std::string& variable) const
{
    auto vref = getVariableInformation(variable);
    if (vref.index >= 0) {
        return {vref.valueRef};
    }
    return emptyVset();
}

FmiVariableSet FmiInfo::getVariableSet(unsigned int index) const
{
    if (index < variables.size()) {
        return {variables[index].valueRef};
    }
    return emptyVset();
}

FmiVariableSet FmiInfo::getOutputReferences() const
{
    FmiVariableSet vset;
    vset.reserve(outputs.size());
    for (const auto& outInd : outputs) {
        vset.push(variables[outInd].valueRef);
    }
    return vset;
}

FmiVariableSet FmiInfo::getInputReferences() const
{
    FmiVariableSet vset;
    vset.reserve(inputs.size());
    for (const auto& inInd : inputs) {
        vset.push(variables[inInd].valueRef);
    }
    return vset;
}

std::vector<std::string> FmiInfo::getVariableNames(const std::string& type) const
{
    std::vector<std::string> vnames;
    if (type == "state") {
        for (const auto& varIndex : states) {
            vnames.push_back(variables[varIndex].name);
        }
    } else {
        const FmiCausality caus = type;
        for (const auto& var : variables) {
            if ((caus == FmiCausalityType::ANY) || (var.causality == caus)) {
                vnames.push_back(var.name);
            }
        }
    }

    return vnames;
}

static const std::vector<int>& emptyVec()
{
    static const std::vector<int> emptyVector;
    return emptyVector;
}

const std::vector<int>& FmiInfo::getVariableIndices(const std::string& type) const
{
    if (type == "state") {
        return states;
    }
    if (type == "deriv") {
        return deriv;
    }
    if (type == "parameter") {
        return parameters;
    }
    if ((type == "inputs") || (type == "input")) {
        return inputs;
    }
    if ((type == "outputs") || (type == "output")) {
        return outputs;
    }
    if (type == "local") {
        return local;
    }
    if (type == "unknown") {
        return initUnknown;
    }
    return emptyVec();
}

/** get the variable indices of the derivative dependencies*/
const std::vector<std::pair<index_t, int>>& FmiInfo::getDerivDependencies(int variableIndex) const
{
    return derivDep.getSet(variableIndex);
}
const std::vector<std::pair<index_t, int>>& FmiInfo::getOutputDependencies(int variableIndex) const
{
    return outputDep.getSet(variableIndex);
}
const std::vector<std::pair<index_t, int>>& FmiInfo::getUnknownDependencies(int variableIndex) const
{
    return unknownDep.getSet(variableIndex);
}

void FmiInfo::loadFmiHeader(std::shared_ptr<ReaderElement>& readerElementPtr)
{
    auto att = readerElementPtr->getFirstAttribute();
    while (att.isValid()) {
        headerInfo.emplace(att.getName(), att.getText());
        auto lcname = convertToLowerCase(att.getName());
        if (lcname != att.getName()) {
            headerInfo.emplace(convertToLowerCase(att.getName()), att.getText());
        }
        att = readerElementPtr->getNextAttribute();
    }
    if (readerElementPtr->hasAttribute("numberOfEventIndicators")) {
        eventIndicators =
            readFmiInteger<int>(readerElementPtr->getAttributeText("numberOfEventIndicators"),
                                "numberOfEventIndicators");
    }
    if (readerElementPtr->hasElement("ModelExchange")) {
        meCapabilities.set(MODEL_EXCHANGE_CAPABLE, true);
        readerElementPtr->moveToFirstChild("ModelExchange");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "modelIdentifier") {
                headerInfo["MEIdentifier"] = att.getText();
                headerInfo["meidentifier"] = att.getText();
            } else {
                loadFmuFlag(meCapabilities, att);
            }

            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    }
    if (readerElementPtr->hasElement("CoSimulation")) {
        readerElementPtr->moveToFirstChild("CoSimulation");
        csCapabilities.set(CO_SIMULATION_CAPABLE, true);
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "modelIdentifier") {
                headerInfo["CoSimIdentifier"] = att.getText();
                headerInfo["cosimidentifier"] = att.getText();
            } else if (att.getName() == "maxOutputDerivativeOrder") {
                maxOrder = readFmiInteger<int>(att.getText(), att.getName());
            } else {
                loadFmuFlag(csCapabilities, att);
            }

            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    }
    capabilities |= meCapabilities | csCapabilities;
    if (readerElementPtr->hasElement("DefaultExperiment")) {
        readerElementPtr->moveToFirstChild("DefaultExperiment");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "startTime") {
                defaultExperiment.startTime = att.getValue();
            } else if (att.getName() == "stopTime") {
                defaultExperiment.stopTime = att.getValue();
            } else if (att.getName() == "stepSize") {
                defaultExperiment.stepSize = att.getValue();
            } else if (att.getName() == "tolerance") {
                defaultExperiment.tolerance = att.getValue();
            }

            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    }
}

static void loadUnitInfo(std::shared_ptr<ReaderElement>& readerElementPtr, FmiUnit& unitInfo);

void FmiInfo::loadUnitInformation(std::shared_ptr<ReaderElement>& readerElementPtr)
{
    readerElementPtr->bookmark();
    readerElementPtr->moveToFirstChild("UnitDefinitions");
    readerElementPtr->moveToFirstChild("Unit");
    int vcount = 0;
    while (readerElementPtr->isValid()) {
        readerElementPtr->moveToNextSibling("Unit");
        ++vcount;
    }
    units.resize(vcount);
    readerElementPtr->moveToParent();
    // now load the variables
    readerElementPtr->moveToFirstChild("Unit");
    int unitIndex = 0;
    while (readerElementPtr->isValid()) {
        loadUnitInfo(readerElementPtr, units[unitIndex]);
        readerElementPtr->moveToNextSibling("Unit");
        ++unitIndex;
    }
    readerElementPtr->restore();
}

static void loadUnitInfo(std::shared_ptr<ReaderElement>& readerElementPtr, FmiUnit& unitInfo)
{
    unitInfo.name = readerElementPtr->getAttributeText("name");
    if (readerElementPtr->hasElement("BaseUnit")) {
        unitInfo.hasBaseUnit = true;
        readerElementPtr->moveToFirstChild("BaseUnit");
        auto att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "offset") {
                unitInfo.offset = att.getValue();
            } else if (att.getName() == "factor") {
                unitInfo.factor = att.getValue();
            } else {
                unitInfo.baseUnits.emplace_back(att.getName(), att.getValue());
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
        unitInfo.buildBaseUnit();
    }

    if (readerElementPtr->hasElement("DisplayUnit")) {
        readerElementPtr->moveToFirstChild("DisplayUnit");
        while (readerElementPtr->isValid()) {
            UnitDef displayUnit;
            displayUnit.name = readerElementPtr->getAttributeText("name");
            if (readerElementPtr->hasAttribute("factor")) {
                displayUnit.factor = readerElementPtr->getAttributeValue("factor");
            }
            if (readerElementPtr->hasAttribute("offset")) {
                displayUnit.offset = readerElementPtr->getAttributeValue("offset");
            }
            unitInfo.displayUnits.push_back(displayUnit);
            readerElementPtr->moveToNextSibling("DisplayUnit");
        }
        readerElementPtr->moveToParent();
    }
}

static void loadTypeInfo(std::shared_ptr<ReaderElement>& readerElementPtr,
                         FmiTypeDefinition& typeInfo);

void FmiInfo::loadTypeInformation(std::shared_ptr<ReaderElement>& readerElementPtr)
{
    readerElementPtr->bookmark();
    readerElementPtr->moveToFirstChild("TypeDefinitions");
    readerElementPtr->moveToFirstChild("SimpleType");
    int vcount{0};
    while (readerElementPtr->isValid()) {
        readerElementPtr->moveToNextSibling("SimpleType");
        ++vcount;
    }
    types.resize(vcount);
    readerElementPtr->moveToParent();
    // now load the types
    readerElementPtr->moveToFirstChild("SimpleType");
    int typeIndex{0};
    while (readerElementPtr->isValid()) {
        loadTypeInfo(readerElementPtr, types[typeIndex]);
        readerElementPtr->moveToNextSibling("SimpleType");
        ++typeIndex;
    }
    readerElementPtr->restore();
}

static void loadTypeInfo(std::shared_ptr<ReaderElement>& readerElementPtr,
                         FmiTypeDefinition& typeInfo)
{
    typeInfo.name = readerElementPtr->getAttributeText("name");
    if (readerElementPtr->hasAttribute("description")) {
        typeInfo.description = readerElementPtr->getAttributeText("description");
    }

    if (readerElementPtr->hasElement("Real")) {
        typeInfo.type = FmiVariableType::REAL;
        readerElementPtr->moveToFirstChild("Real");
        auto att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "quantity") {
                typeInfo.quantity = att.getText();
            } else if (att.getName() == "unit") {
                typeInfo.unit = att.getText();
            } else if (att.getName() == "displayUnit") {
                typeInfo.displayUnit = att.getText();
            } else if (att.getName() == "relativeQuantity") {
                typeInfo.relativeQuantity = att.getText() == "true" || att.getText() == "1";
            } else if (att.getName() == "min") {
                typeInfo.min = att.getValue();
            } else if (att.getName() == "max") {
                typeInfo.max = att.getValue();
            } else if (att.getName() == "nominal") {
                typeInfo.nominal = att.getValue();
            } else if (att.getName() == "unbounded") {
                typeInfo.unbounded = att.getValue() != 0;
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("Integer")) {
        typeInfo.type = FmiVariableType::INTEGER;
        readerElementPtr->moveToFirstChild("Integer");
        auto att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "quantity") {
                typeInfo.quantity = att.getText();
            } else if (att.getName() == "min") {
                typeInfo.min = att.getValue();
            } else if (att.getName() == "max") {
                typeInfo.max = att.getValue();
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("Enumeration")) {
        typeInfo.type = FmiVariableType::ENUMERATION;
        readerElementPtr->moveToFirstChild("Enumeration");
        auto att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "quantity") {
                typeInfo.quantity = att.getText();
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("String")) {
        typeInfo.type = FmiVariableType::STRING;
    } else if (readerElementPtr->hasElement("Boolean")) {
        typeInfo.type = FmiVariableType::BOOLEAN;
    }
}

/** load a single variable information from the XML
@param[in] readerElementPtr the ReaderElement to load from
@param[out] vInfo the variable information to store the data to
*/
static void loadVariableInfo(std::shared_ptr<ReaderElement>& readerElementPtr,
                             VariableInformation& vInfo);

/*
valueReference="100663424"
description="Constant output value"
variability="tunable"
*/

static constexpr char scalarVString[] = "ScalarVariable";
void FmiInfo::loadVariables(std::shared_ptr<ReaderElement>& readerElementPtr)
{
    readerElementPtr->bookmark();
    readerElementPtr->moveToFirstChild("ModelVariables");
    // Loop over the variables to be able to allocate memory efficiently later on
    readerElementPtr->moveToFirstChild(scalarVString);
    int vcount = 0;

    while (readerElementPtr->isValid()) {
        ++vcount;
        readerElementPtr->moveToNextSibling(scalarVString);
    }
    variables.resize(vcount);
    readerElementPtr->moveToParent();
    // now load the variables
    readerElementPtr->moveToFirstChild(scalarVString);
    int variableIndex = 0;
    while (readerElementPtr->isValid()) {
        loadVariableInfo(readerElementPtr, variables[variableIndex]);
        variables[variableIndex].index = variableIndex;
        auto res = variableLookup.emplace(variables[variableIndex].name, variableIndex);
        if (!res.second) {  // if we failed on the emplace operation, then we need to override
            // this should be unusual but it is possible
            variableLookup[variables[variableIndex].name] = variableIndex;
        }
        // this one may fail and that is ok since this is a secondary detection mechanism for purely
        // lower case parameters and may not be needed
        variableLookup.emplace(convertToLowerCase(variables[variableIndex].name), variableIndex);
        switch (variables[variableIndex].causality.value()) {
            case FmiCausalityType::PARAMETER:
                parameters.push_back(variableIndex);
                break;
            case FmiCausalityType::LOCAL:
                local.push_back(variableIndex);
                break;
            case FmiCausalityType::INPUT:
                inputs.push_back(variableIndex);
                break;
            default:
                break;
        }
        readerElementPtr->moveToNextSibling(scalarVString);
        ++variableIndex;
    }
    readerElementPtr->restore();
}

static void loadVariableInfo(std::shared_ptr<ReaderElement>& readerElementPtr,
                             VariableInformation& vInfo)
{
    vInfo.valueRef =
        readFmiInteger<fmi2ValueReference>(readerElementPtr->getAttributeText("valueReference"),
                                           "valueReference");
    auto att = readerElementPtr->getFirstAttribute();
    while (att.isValid()) {
        if (att.getName() == "name") {
            vInfo.name = att.getText();
        } else if (att.getName() == "description") {
            vInfo.description = att.getText();
        } else if (att.getName() == "variability") {
            vInfo.variability = att.getText();
        } else if (att.getName() == "causality") {
            vInfo.causality = att.getText();
        } else if (att.getName() == "initial") {
            vInfo.initial = att.getText();
        }
        att = readerElementPtr->getNextAttribute();
    }
    if (readerElementPtr->hasElement("Real")) {
        vInfo.type = FmiVariableType::REAL;
        readerElementPtr->moveToFirstChild("Real");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "declaredType") {
                vInfo.declType = att.getText();
            } else if (att.getName() == "unit") {
                vInfo.unit = att.getText();
            } else if (att.getName() == "displayUnit") {
                vInfo.displayUnit = att.getText();
            } else if (att.getName() == "relativeQuantity") {
                vInfo.relativeQuantity = att.getText() == "true" || att.getText() == "1";
            } else if (att.getName() == "start") {
                vInfo.start = att.getValue();
            } else if (att.getName() == "derivative") {
                vInfo.derivative = true;
                vInfo.derivativeIndex = readFmiInteger<int>(att.getText(), att.getName(), 1);
            } else if (att.getName() == "min") {
                vInfo.min = att.getValue();
            } else if (att.getName() == "max") {
                vInfo.max = att.getValue();
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("Boolean")) {
        vInfo.type = FmiVariableType::BOOLEAN;
        readerElementPtr->moveToFirstChild("Boolean");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "start") {
                vInfo.start = (att.getText() == "true") ? 1.0 : 0.0;
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("String")) {
        vInfo.type = FmiVariableType::STRING;
        readerElementPtr->moveToFirstChild("String");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "start") {
                vInfo.initial = att.getText();
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    } else if (readerElementPtr->hasElement("Integer")) {
        vInfo.type = FmiVariableType::INTEGER;
        readerElementPtr->moveToFirstChild("Integer");
        att = readerElementPtr->getFirstAttribute();
        while (att.isValid()) {
            if (att.getName() == "start") {
                vInfo.initial = att.getValue();
            } else if (att.getName() == "min") {
                vInfo.min = att.getValue();
            } else if (att.getName() == "max") {
                vInfo.max = att.getValue();
            }
            att = readerElementPtr->getNextAttribute();
        }
        readerElementPtr->moveToParent();
    }
}

static auto depkindNum(const std::string& depknd)
{
    if (depknd == "dependent") {
        return 1;
    }
    if (depknd == "fixed") {
        return 2;
    }
    if (depknd == "constant") {
        return 3;
    }
    if (depknd == "tunable") {
        return 4;
    }
    if (depknd == "discrete") {
        return 5;
    }
    return 6;
}

static constexpr char unknownString[] = "Unknown";
static constexpr char depString[] = "dependencies";
static constexpr char depKindString[] = "dependenciesKind";

static void loadDependencies(std::shared_ptr<ReaderElement>& readerElementPtr,
                             std::vector<int>& store,
                             MatrixData<int>& depData)
{
    using gmlc::utilities::stringOps::delimiter_compression;
    using gmlc::utilities::stringOps::splitline;

    readerElementPtr->moveToFirstChild(unknownString);
    while (readerElementPtr->isValid()) {
        const auto row =
            readFmiInteger<int>(readerElementPtr->getAttributeText("index"), "index", 1);
        if (std::cmp_greater(row, depData.rowLimit())) {
            throw std::invalid_argument("FMI 2 model structure index is outside ModelVariables");
        }
        constexpr char whitespace[] = " \t\r\n";
        const auto dependencies = splitline(readerElementPtr->getAttributeText(depString),
                                            whitespace,
                                            delimiter_compression::on);
        const auto kinds = splitline(readerElementPtr->getAttributeText(depKindString),
                                     whitespace,
                                     delimiter_compression::on);
        if (!kinds.empty() && kinds.size() != dependencies.size()) {
            throw std::invalid_argument("FMI 2 dependencies and dependenciesKind counts differ");
        }
        store.push_back(row - 1);
        for (size_t dependencyIndex = 0; dependencyIndex < dependencies.size(); ++dependencyIndex) {
            const auto dependency = readFmiInteger<int>(dependencies[dependencyIndex], depString);
            if (std::cmp_greater(dependency, depData.rowLimit())) {
                throw std::invalid_argument("FMI 2 dependency index is outside ModelVariables");
            }
            if (dependency > 0) {
                depData.assign(row - 1,
                               dependency - 1,
                               kinds.empty() ? 1 : depkindNum(kinds[dependencyIndex]));
            }
        }
        readerElementPtr->moveToNextSibling(unknownString);
    }
    readerElementPtr->moveToParent();
}

void FmiInfo::loadStructure(std::shared_ptr<ReaderElement>& readerElementPtr)
{
    readerElementPtr->bookmark();
    // get the output dependencies
    outputDep.setRowLimit(static_cast<index_t>(variables.size()));
    readerElementPtr->moveToFirstChild("ModelStructure");

    readerElementPtr->moveToFirstChild("Outputs");
    if (readerElementPtr->isValid()) {
        loadDependencies(readerElementPtr, outputs, outputDep);
    }
    readerElementPtr->moveToParent();
    // get the derivative dependencies
    readerElementPtr->moveToFirstChild("Derivatives");
    derivDep.setRowLimit(static_cast<index_t>(variables.size()));
    if (readerElementPtr->isValid()) {
        loadDependencies(readerElementPtr, deriv, derivDep);
        for (const auto& der : deriv) {
            // FMI 2 XML indices are one-based, while our variable indices are zero-based.
            const auto state = variables[der].derivativeIndex;
            if (state < 1 || std::cmp_greater(state, variables.size())) {
                throw std::invalid_argument("FMI 2 derivative has an invalid state index");
            }
            states.push_back(state - 1);
        }
    }

    readerElementPtr->moveToParent();
    // get the initial unknowns dependencies
    unknownDep.setRowLimit(static_cast<index_t>(variables.size()));
    readerElementPtr->moveToFirstChild("InitialUnknowns");
    if (readerElementPtr->isValid()) {
        loadDependencies(readerElementPtr, initUnknown, unknownDep);
    }
    readerElementPtr->restore();
}

bool checkType(const VariableInformation& info, FmiVariableType type, FmiCausalityType caus)
{
    if (!(info.causality == caus)) {
        if ((info.causality != FmiCausalityType::INPUT) || (caus != FmiCausalityType::PARAMETER)) {
            return false;
        }
    }
    if (info.type == type) {
        return true;
    }
    if (type == FmiVariableType::NUMERIC) {
        switch (info.type.value()) {
            case FmiVariableType::BOOLEAN:
            case FmiVariableType::INTEGER:
            case FmiVariableType::REAL:
            case FmiVariableType::ENUMERATION:
                return true;
            default:
                return false;
        }
    }
    return false;
}
