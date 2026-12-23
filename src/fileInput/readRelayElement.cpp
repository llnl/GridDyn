/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "elementReaderTemplates.hpp"
#include "griddyn/Generator.h"
#include "griddyn/GridArea.h"
#include "griddyn/GridBus.h"
#include "griddyn/Relay.h"
#include "griddyn/loads/ZipLoad.h"
#include "readElement.h"
#include <string>

namespace griddyn {
using readerConfig::defMatchType;
namespace {
    const IgnoreListType& relayIgnoreElements()
    {
        static const auto* ignoreElements = new IgnoreListType{"area", "sink", "source", "target"};
        return *ignoreElements;
    }
}  // namespace
static constexpr char relayComponentName[] = "relay";

// "aP" is the XML element passed from the reader
/// Locate or construct a relay from the element and configure its target and controls.
Relay* readRelayElement(std::shared_ptr<ReaderElement>& element,
                        ReaderInfo& readerInformation,
                        CoreObject* searchObject)
{
    auto riScope = readerInformation.newScope();

    // check the rest of the elements

    // boiler plate code to setup the object from references or new object
    // check for the area field
    CoreObject* defaultTargetObject = searchObject;
    Relay* relay = nullptr;
    searchObject = updateSearchObject<GridPrimary>(element, readerInformation, searchObject);
    if (dynamic_cast<GridArea*>(searchObject) == nullptr) {
        if (searchObject != nullptr) {
            searchObject = searchObject->getRoot();
        }
    }

    std::string relayType = getElementField(element, "type", defMatchType);
    if (relayType.empty()) {  // if the relay is a subobject of specific type of object then adjust
                              // the relay to match
        const std::string elementType = gmlc::utilities::convertToLowerCase(element->getName());
        if (elementType == relayComponentName) {
            relayType = getElementField(element, "ref", defMatchType);
            if (relayType.empty()) {
                // no type information so generate default relay of a specific type
                if (dynamic_cast<GridBus*>(defaultTargetObject) != nullptr) {
                    relay = static_cast<Relay*>(
                        CoreObjectFactory::instance()->createObject(relayComponentName, "bus"));
                } else if (dynamic_cast<ZipLoad*>(defaultTargetObject) != nullptr) {
                    relay = static_cast<Relay*>(
                        CoreObjectFactory::instance()->createObject(relayComponentName, "load"));
                } else if (dynamic_cast<Generator*>(defaultTargetObject) != nullptr) {
                    relay = static_cast<Relay*>(
                        CoreObjectFactory::instance()->createObject(relayComponentName, "gen"));
                }
            }
        }
    }
    relay = elementReaderSetup(element, relay, relayComponentName, readerInformation, searchObject);

    CoreObject* targetObj = nullptr;
    std::string objectName = getElementField(element, "target", defMatchType);
    if (!objectName.empty()) {
        objectName = readerInformation.checkDefines(objectName);
        targetObj = locateObject(objectName, searchObject);
        if (targetObj == nullptr) {
            WARNPRINT(READER_WARN_IMPORTANT, "Unable to locate target object " << objectName);
        }
    }

    if (targetObj != nullptr) {
        relay->setSource(targetObj);
        relay->setSink(targetObj);
    } else {
        objectName = getElementField(element, "source", defMatchType);
        if (objectName.empty()) {
            targetObj = defaultTargetObject;
        } else if (searchObject != nullptr) {
            objectName = readerInformation.checkDefines(objectName);
            targetObj = locateObject(objectName, searchObject);
        }
        if (targetObj != nullptr) {
            relay->setSource(targetObj);
        }

        objectName = getElementField(element, "sink", defMatchType);
        if (objectName.empty()) {
            targetObj = defaultTargetObject;
        } else if (searchObject != nullptr) {
            objectName = readerInformation.checkDefines(objectName);
            targetObj = locateObject(objectName, searchObject);
        }
        if (targetObj != nullptr) {
            relay->setSink(targetObj);
        }
    }

    loadElementInformation(
        relay, element, relayComponentName, readerInformation, relayIgnoreElements());

    LEVELPRINT(READER_NORMAL_PRINT, "loaded relay " << relay->getName());

    readerInformation.closeScope(riScope);
    return relay;
}

}  // namespace griddyn
