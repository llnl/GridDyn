/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "elementReaderTemplates.hpp"
#include "formatInterpreters/XmlReaderElement.h"
#include "formatInterpreters/jsonReaderElement.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/measurement/Collector.h"
#include "readElement.h"
#include "readerHelper.h"
#include <filesystem>
#include <string>
#include <utility>

namespace griddyn {
using readerConfig::defMatchType;

namespace {
    void loadDefaultObjectTranslations(ReaderInfo& readerInformation);

    const IgnoreListType& simIgnoreFields()
    {
        static const auto* ignoreFields =
            new IgnoreListType{"version", "basepower", "interareatransfer", "helics"};
        return *ignoreFields;
    }

    bool isMasterObject(const CoreObject* searchObject, const GridSimulation* simulationObject);

    void readHelicsConfiguration(const ReaderElement& model,
                                 ReaderInfo& reader,
                                 GridSimulation& simulation)
    {
        std::string config;
        if (const auto* json = dynamic_cast<const JsonReaderElement*>(&model)) {
            const auto* section = json->getMember("helics");
            if (section == nullptr) {
                return;
            }
            if (!section->is_object() || section->empty()) {
                throw FileOperationError("expected a nonempty HELICS configuration object in '" +
                                         reader.sourceFile + "'");
            }
            config = section->dump();
        } else if (const auto* xml = dynamic_cast<const XmlReaderElement*>(&model);
                   xml != nullptr && xml->hasElement("helics")) {
            const auto section = xml->firstChild("helics");
            const auto file = reader.checkDefines(section->getAttributeText("config"));
            if (file.empty() || section->nextSibling("helics")) {
                throw FileOperationError("expected one <helics config=\"...\"> in '" +
                                         reader.sourceFile + "'");
            }
            const auto directory = std::filesystem::path(reader.sourceFile).parent_path();
            config = std::filesystem::absolute(directory / file).lexically_normal().string();
        } else {
            return;
        }

        auto* grid = dynamic_cast<GridDynSimulation*>(&simulation);
        if (grid == nullptr || !grid->getHelicsConfiguration().empty()) {
            throw FileOperationError("multiple or unsupported HELICS configurations in '" +
                                     reader.sourceFile + "'");
        }
        grid->setHelicsConfiguration(std::move(config));
    }
}  // namespace

static constexpr char libstring[] = "library";
// read XML file
// CoreObject * readSimXMLFile(const std::string &fileName, CoreObject *gco, const std::string
// prefix, ReaderInfo *ri) const
/// Read a simulation element and apply the configuration to an existing or new simulation.
GridSimulation* readSimulationElement(std::shared_ptr<ReaderElement>& element,
                                      ReaderInfo& readerInformation,
                                      CoreObject* searchObject,
                                      GridSimulation* simulationObject)
{
    // pointers
    const bool isMaster = isMasterObject(searchObject, simulationObject);

    auto riScope = readerInformation.newScope();

    loadDefines(element, readerInformation);
    loadDirectories(element, readerInformation);
    if (isMaster) {
        loadDefaultObjectTranslations(readerInformation);
    }
    loadTranslations(element, readerInformation);
    loadCustomSections(element, readerInformation);
    GridSimulation* simulation = elementReaderSetup(
        element, simulationObject, "simulation", readerInformation, searchObject);
    readHelicsConfiguration(*element, readerInformation, *simulation);

    // load the simulation name and id
    const std::string simulationName = getElementField(element, "name", defMatchType);
    if (!simulationName.empty()) {
        simulation->setName(simulationName);
    }
    // load the file version
    const std::string versionString = getElementField(element, "version", defMatchType);
    if (!versionString.empty()) {
        simulation->set("version", versionString);
    }
    setIndex(element, simulation, readerInformation);
    // load any other attributes
    objSetAttributes(
        simulation, element, simulation->getName(), readerInformation, simIgnoreFields());

    if (isMaster) {
        const std::string basePowerText = getElementField(element, "basepower", defMatchType);
        if (!basePowerText.empty()) {
            const double basePowerValue = interpretString(basePowerText, readerInformation);
            readerInformation.base = basePowerValue;
            simulation->set("basepower", basePowerValue);
        }
    }
    // load the libraries
    if (element->hasElement(libstring)) {
        element->moveToFirstChild(libstring);
        while (element->isValid()) {
            readLibraryElement(element, readerInformation);
            element->moveToNextSibling(libstring);
        }
        element->moveToParent();
    }

    readImports(element, readerInformation, simulation, false);

    // load all other objects besides bus and area
    loadSubObjects(element, readerInformation, simulation);

    // Solvers must be registered before simulation parameters are applied because
    // defdae, defpowerflow, defdynalg, and defdyndiff can refer to them by name.
    element->moveToFirstChild("solver");
    while (element->isValid()) {
        loadSolverElement(element, readerInformation, dynamic_cast<GridDynSimulation*>(simulation));
        element->moveToNextSibling("solver");
    }
    element->moveToParent();

    paramLoopElement(
        simulation, element, simulation->getName(), readerInformation, simIgnoreFields());

    // read imports marked final
    readImports(element, readerInformation, simulation, true);

    if (isMaster) {
        const int busCount = simulation->getInt("totalbuscount");
        const int linkCount = simulation->getInt("totallinkcount");

        LEVELPRINT(READER_NORMAL_PRINT, "loaded Power simulation " << simulation->getName());
        LEVELPRINT(READER_SUMMARY_PRINT, "Summary: " << busCount << " buses Loaded ");
        LEVELPRINT(READER_SUMMARY_PRINT, "Summary: " << linkCount << " links Loaded ");
        if (!readerInformation.collectors.empty()) {
            LEVELPRINT(READER_SUMMARY_PRINT,
                       "Summary: " << readerInformation.collectors.size() << " collectors Loaded ");
        }
        if (!readerInformation.events.empty()) {
            LEVELPRINT(READER_SUMMARY_PRINT,
                       "Summary: " << readerInformation.events.size() << " events Loaded ");
        }
        for (auto& col : readerInformation.collectors) {
            auto* owner = col->getOwner();
            if (owner != nullptr) {
                try {
                    owner->addHelper(col);
                }
                catch (const ObjectAddFailure&) {
                    WARNPRINT(READER_WARN_IMPORTANT,
                              "Collector: " << col->getName() << " unable to be added to "
                                            << owner->getName());
                    simulation->add(col);
                }
            } else {
                simulation->add(col);
            }
        }
        // add the events
        simulation->add(readerInformation.events);
    }

    readerInformation.closeScope(riScope);

    return simulation;
}

namespace {
    void loadDefaultObjectTranslations(ReaderInfo& readerInformation)
    {
        readerInformation.addTranslate("fuse", "relay");
        readerInformation.addTranslate("breaker", "relay");
        readerInformation.addTranslate("sensor", "relay");
        readerInformation.addTranslate("control", "relay");
        readerInformation.addTranslate("pmu", "relay");
        readerInformation.addTranslate("controlblock", "block");
        readerInformation.addTranslate("model", "genmodel");
        readerInformation.addTranslate("gen", "generator");
        readerInformation.addTranslate("transformer", "link");
        readerInformation.addTranslate("line", "link");
        readerInformation.addTranslate("tie", "link");
        readerInformation.addTranslate("subsystem", "link");
        readerInformation.addTranslate("busmodify", "bus");
        readerInformation.addTranslate("areamodify", "area");
        readerInformation.addTranslate("linkmodify", "link");
        readerInformation.addTranslate("gov", "governor");
        readerInformation.addTranslate("recorder", "collector");
        readerInformation.addTranslate("player", "event");
        readerInformation.addTranslate("scenario", "event");
        readerInformation.addTranslate("loop", "array");
    }

    bool isMasterObject(const CoreObject* searchObject, const GridSimulation* simulationObject)
    {
        if (searchObject != nullptr) {
            return (simulationObject != nullptr) ? (isSameObject(searchObject, simulationObject)) :
                                                   false;
        }
        return (simulationObject != nullptr) ? (simulationObject->isRoot()) : true;
        // return true if both are null since any new object would then be master
    }
}  // namespace

}  // namespace griddyn
