/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "griddyn/gridDynDefinitions.hpp"
#include <iosfwd>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#define READER_DEFAULT_PRINT READER_NO_PRINT

#define LEVELPRINT(LEVEL, X)                                                                       \
    if (LEVEL <= readerConfig::printMode) (std::cout << X << '\n')

#define WARNPRINT(LEVEL, X)                                                                        \
    if (LEVEL <= readerConfig::warnMode)                                                           \
    (++readerConfig::warnCount,                                                                    \
     std::cout << "WARNING(" << readerConfig::warnCount << "): " << X << '\n')

// helper function for grabbing parameters and attributes from an xml file

namespace griddyn {
class GridParameter;
class ReaderInfo;
class CoreObject;
class BasicReaderInfo;
class GridBus;
class Link;

void validateInputFile(const std::string& fileName);
std::ifstream openInputFile(const std::string& fileName);

void processParamString(GridParameter& param, ReaderInfo& readerInformation);

/** Select the parent for an imported link.
 * @param parentObject Default parent and boundary of the imported network.
 * @param link Link whose terminal buses have already been assigned.
 * @return The buses' common immediate GridArea if the link has two terminals and
 *         that area is within parentObject; otherwise parentObject.
 */
CoreObject* getReaderLinkParent(CoreObject* parentObject, const Link* link);

/** Collect case objects in user ID order, including sparse IDs and nested areas. */
void getCaseExportObjects(const CoreObject* network,
                          std::vector<GridBus*>& buses,
                          std::vector<Link*>& links);

double convertBV(std::string& baseVoltageCode);

/// Rows of numeric values read from a MATLAB array.
using mArray = std::vector<std::vector<double>>;

double interpretString(const std::string& command, ReaderInfo& ReaderInformation);

// NOTE:PT I am leaving these as size_t since they are part of file reading and text location types
// and spread across multiple files
void readMatlabArray(const std::string& text,
                     size_t start,
                     mArray& matlabArray,
                     double invalidValue = 0.0);
bool readMatlabArray(const std::string& name,
                     const std::string& text,
                     mArray& matlabArray,
                     double invalidValue = 0.0);
stringVec readMatlabCellArray(const std::string& text, size_t start);
void removeMatlabComments(std::string& text);

void loadPSAT(CoreObject* parentObject,
              const std::string& fileText,
              const BasicReaderInfo& readerOptions);
void loadMatPower(CoreObject* parentObject,
                  const std::string& fileText,
                  const std::string& baseName,
                  const BasicReaderInfo& readerOptions);
void loadPyPower(CoreObject* parentObject,
                 const std::string& fileName,
                 const BasicReaderInfo& readerOptions);
void loadMatDyn(CoreObject* parentObject, const std::string& fileText, const BasicReaderInfo& bri);
void loadMatDynEvent(CoreObject* parentObject,
                     const std::string& fileText,
                     const BasicReaderInfo& bri);

}  // namespace griddyn
