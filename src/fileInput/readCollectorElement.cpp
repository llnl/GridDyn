/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "core/FactoryTemplates.hpp"
#include "core/ObjectInterpreter.h"
#include "elementReaderTemplates.hpp"
#include "fileInput.h"
#include "griddyn/measurement/Collector.h"
#include "readElement.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <string>

namespace griddyn {
static constexpr char nameString[] = "name";

namespace {
    const IgnoreListType& collectorIgnoreStrings()
    {
        static const auto* ignoreStrings = new IgnoreListType{"file",
                                                              "filename",
                                                              "sink",
                                                              "name",
                                                              "column",
                                                              "offset",
                                                              "units",
                                                              "unit",
                                                              "gain",
                                                              "bias",
                                                              "field",
                                                              "target",
                                                              "type"};
        return *ignoreStrings;
    }
}  // namespace

static constexpr char collectorNameString[] = "collector";

/// Build a collector from an element and resolve its recorded fields relative to the target.
int loadCollectorElement(std::shared_ptr<ReaderElement>& element,
                         CoreObject* obj,
                         ReaderInfo& readerInformation)
{
    const int ret = FUNCTION_EXECUTION_SUCCESS;
    std::string name = readerInformation.checkDefines(
        getElementField(element, nameString, readerConfig::defMatchType));
    const std::string fileName = readerInformation.checkDefines(
        getElementFieldOptions(element, {"file", "filename", "sink"}, readerConfig::defMatchType));
    std::string type = readerInformation.checkDefines(
        getElementField(element, "type", readerConfig::defMatchType));

    auto collectorObject = readerInformation.findCollector(name, fileName);
    if ((!type.empty()) && (name.empty()) && (fileName.empty())) {
        collectorObject = nullptr;
    }
    if (type.empty()) {
        if (element->getName() != collectorNameString) {
            type = element->getName();
        }
    }

    if (!collectorObject) {
        collectorObject = makeCollector(type, name);

        readerInformation.collectors.push_back(collectorObject);
    }
    if (!fileName.empty()) {
        collectorObject->set("file", fileName);
    }

    GridGrabberInfo grabberInfo;
    name = getElementField(element, "target", readerConfig::defMatchType);
    if (!name.empty()) {
        name = readerInformation.checkDefines(name);
        grabberInfo.m_target = name;
    }
    auto fieldList = getElementFieldMultiple(element, "field", readerConfig::defMatchType);

    if (!fieldList.empty()) {
        grabberInfo.field = "";
        for (auto& fieldString : fieldList) {
            fieldString = readerInformation.checkDefines(fieldString);
            if (grabberInfo.field.empty()) {
                grabberInfo.field = fieldString;
            } else {
                grabberInfo.field += "; " + fieldString;
            }
        }
    }

    std::string elementText = getElementField(element, "bias", readerConfig::defMatchType);
    if (!elementText.empty()) {
        grabberInfo.bias = interpretString(elementText, readerInformation);
    }
    elementText = getElementField(element, "gain", readerConfig::defMatchType);
    if (!elementText.empty()) {
        grabberInfo.gain = interpretString(elementText, readerInformation);
    }
    elementText = getElementFieldOptions(element, {"units", "unit"}, readerConfig::defMatchType);
    if (!elementText.empty()) {
        elementText = readerInformation.checkDefines(elementText);
        grabberInfo.outputUnits = units::unit_cast_from_string(elementText);
    }
    elementText = getElementField(element, "column", readerConfig::defMatchType);
    if (!elementText.empty()) {
        const auto column = truncateToInteger<int>(interpretString(elementText, readerInformation));
        grabberInfo.column = column.valueOr(grabberInfo.column);
    }
    elementText = getElementField(element, "offset", readerConfig::defMatchType);
    if (!elementText.empty()) {
        const auto offset =
            truncateToInteger<index_t>(interpretString(elementText, readerInformation));
        grabberInfo.offset = offset.valueOr(grabberInfo.offset);
        if (!grabberInfo.field.empty()) {
            WARNPRINT(READER_WARN_ALL, "specifying a field in Collector overrides the offset");
        }
    }
    // now load the other fields for the Collector

    setAttributes(collectorObject.get(),
                  element,
                  collectorNameString,
                  readerInformation,
                  collectorIgnoreStrings());
    setParams(collectorObject.get(),
              element,
              collectorNameString,
              readerInformation,
              collectorIgnoreStrings());
    CoreObject* targetObj = obj;

    if (!grabberInfo.m_target.empty() && (grabberInfo.m_target != obj->getName())) {
        targetObj = locateObject(grabberInfo.m_target, obj);
    }
    if (targetObj != nullptr) {
        try {
            collectorObject->add(grabberInfo, targetObj);
            if (collectorObject->getName().empty()) {
                collectorObject->setName(targetObj->getName() + "_" + type);
            }
        }
        catch (const AddFailureException&) {
            WARNPRINT(READER_WARN_IMPORTANT,
                      type << " for " << obj->getName() << "cannot find field "
                           << grabberInfo.field);
        }
    } else {
        WARNPRINT(READER_WARN_IMPORTANT,
                  type << " for " << grabberInfo.m_target << "cannot find field "
                       << grabberInfo.field);
    }

    if (collectorObject->getWarningCount() > 0) {
        for (const auto& warning : collectorObject->getWarnings()) {
            WARNPRINT(READER_WARN_IMPORTANT,
                      "recorder " << collectorObject->getName() << " " << warning);
        }
    }
    return ret;
}

}  // namespace griddyn
