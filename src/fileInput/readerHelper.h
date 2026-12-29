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

/// Check that the input path is an accessible regular file.
void validateInputFile(const std::string& fileName);
/// Open an input file and throw FileOperationError when opening fails.
std::ifstream openInputFile(const std::string& fileName);

/// Interpret a string parameter as a numeric expression or expand its reader definitions.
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

/// Convert an encoded bus base-voltage field to its numeric voltage.
double convertBV(std::string& baseVoltageCode);

/// Rows of numeric values read from a MATLAB array.
using mArray = std::vector<std::vector<double>>;

/// Evaluate a numeric expression using the supplied reader context.
double interpretString(const std::string& command, ReaderInfo& ReaderInformation);

/// Numeric field rules for a MATLAB array.
struct MatlabArrayOptions {
    double invalidValue = 0.0;  //!< Fallback when permissive numeric parsing fails.
    size_t firstStrictColumn = 0;  //!< Zero-based index of the first strictly parsed column.
    /// Number of columns that require complete finite tokens and use NaN for invalid fields.
    size_t strictColumnCount = 0;
};

// NOTE:PT I am leaving these as size_t since they are part of file reading and text location types
// and spread across multiple files
/// Parse a MATLAB numeric array beginning at the supplied text position.
void readMatlabArray(const std::string& text,
                     size_t start,
                     mArray& matlabArray,
                     MatlabArrayOptions options = {});
/// Locate and parse a named MATLAB numeric array. Return whether it was found.
bool readMatlabArray(const std::string& name,
                     const std::string& text,
                     mArray& matlabArray,
                     MatlabArrayOptions options = {});
/// Read strings from a MATLAB cell array beginning at the supplied position.
stringVec readMatlabCellArray(const std::string& text, size_t start);
/// Remove MATLAB comment text before interpreting case data.
void removeMatlabComments(std::string& text);

/// Import a PSAT case from its MATLAB source text.
void loadPSAT(CoreObject* parentObject,
              const std::string& fileText,
              const BasicReaderInfo& readerOptions);
/// Import MATPOWER case data using the supplied base filename and reader options.
void loadMatPower(CoreObject* parentObject,
                  const std::string& fileText,
                  const std::string& baseName,
                  const BasicReaderInfo& readerOptions);
/// Read a PYPOWER Python case into the parent network object.
void loadPyPower(CoreObject* parentObject,
                 const std::string& fileName,
                 const BasicReaderInfo& readerOptions);
/// Import machine and controller models from a MatDyn case definition.
void loadMatDyn(CoreObject* parentObject, const std::string& fileText, const BasicReaderInfo& bri);
/// Import MatDyn event definitions for the loaded network.
void loadMatDynEvent(CoreObject* parentObject,
                     const std::string& fileText,
                     const BasicReaderInfo& bri);

}  // namespace griddyn
