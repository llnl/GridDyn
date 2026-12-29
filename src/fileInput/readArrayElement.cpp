/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "elementReaderTemplates.hpp"
#include "fileInput.h"
#include "readElement.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <numeric>
#include <string>
#include <vector>

namespace griddyn {
namespace {
    const IgnoreListType& ignoreArrayVariables()
    {
        static const auto* ignoreVariables =
            new IgnoreListType{"count", "loopvariable", "interval", "start", "stop"};
        return *ignoreVariables;
    }

    int readElementInteger(std::shared_ptr<ReaderElement>& element,
                           const std::string& name,
                           ReaderInfo& ReaderInformation,
                           int defValue);
}  // namespace
// "aP" is the XML element passed from the reader
/// Expand an array element into repeated objects using the reader context.
void readArrayElement(std::shared_ptr<ReaderElement>& element,
                      ReaderInfo& ReaderInformation,
                      CoreObject* parentObject)
{
    auto riScope = ReaderInformation.newScope();
    std::vector<int> indices;

    loadDefines(element, ReaderInformation);
    loadDirectories(element, ReaderInformation);
    // loop through the other children
    //  cd = aP->FirstChildElement (false);
    std::string loopVariable = getElementField(element, "loopvariable", readerConfig::defMatchType);
    if (loopVariable.empty()) {
        loopVariable = "#index";
    }

    ReaderInformation.setKeyObject(parentObject);
    const int count = readElementInteger(element, "count", ReaderInformation, -1);
    const int start = readElementInteger(element, "start", ReaderInformation, 1);
    const int stop = readElementInteger(element, "stop", ReaderInformation, -1);
    const int interval = readElementInteger(element, "interval", ReaderInformation, 1);
    ReaderInformation.setKeyObject(nullptr);
    if (count > 0) {
        indices.resize(count);
        if (interval == 1) {
            std::iota(indices.begin(), indices.end(), start);
        } else {
            int val = start;
            for (auto& indexValue : indices) {
                indexValue = val;
                val += interval;
            }
        }
    } else {
        if (stop > start) {
            int val = start;
            while (val <= stop) {
                indices.push_back(val);
                val += interval;
            }
        } else {
            WARNPRINT(READER_WARN_IMPORTANT, "unable to create array");
        }
    }

    // fill the vector

    for (auto ind : indices) {
        ReaderInformation.addDefinition(loopVariable, std::to_string(ind));
        loadElementInformation(
            parentObject, element, "array", ReaderInformation, ignoreArrayVariables());
    }

    ReaderInformation.closeScope(riScope);
}

namespace {
    int readElementInteger(std::shared_ptr<ReaderElement>& element,
                           const std::string& name,
                           ReaderInfo& ReaderInformation,
                           int defValue)
    {
        auto strVal = getElementField(element, name, readerConfig::defMatchType);
        if (strVal.empty()) {
            return defValue;
        }

        if (const auto integer = parseIntegerField<int>(strVal);
            integer && integer.value != -kBigINT) {
            return integer.value;
        }

        const double value = interpretString(strVal, ReaderInformation);
        if (const auto integer = truncateToInteger<int>(value);
            value > 0 && integer && integer.value < kBigINT) {
            return integer.value;
        }
        WARNPRINT(READER_WARN_IMPORTANT, "Unable to interpret " << name << " variable");
        return defValue;
    }
}  // namespace

}  // namespace griddyn
