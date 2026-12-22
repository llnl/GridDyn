/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

/** @file
define some functions and operations for configuring file reader operations and loading files
*/
#include "../griddyn/gridDynDefinitions.hpp"
#include "ReaderInfo.h"
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace griddyn {
class Event;
class Recorder;

class CoreObject;

class GridDynSimulation;

/// Enable verbose file-reader progress messages.
#define READER_VERBOSE_PRINT 3
/// Enable normal file-reader progress messages.
#define READER_NORMAL_PRINT 2
/// Enable summary-level file-reader output.
#define READER_SUMMARY_PRINT 1
/// Disable file-reader progress output.
#define READER_NO_PRINT 0

/// Report all reader warnings.
#define READER_WARN_ALL 2
/// Report only important reader warnings.
#define READER_WARN_IMPORTANT 1
/// Disable reader warning output.
#define READER_WARN_NONE 0
/** namespace for configuring various options about filereaders such as xml or json*/
namespace readerConfig {
    extern int printMode;  //!< the print level
    extern int warnMode;  //!< the warning mode
    extern int warnCount;  //!< total count of the warnings
    /** set the printMode to a particular level the higher the level the more gets printed*/
    void setPrintMode(int level);
    /** set the warning mode to a specific level*/
    void setWarnMode(int level);
    /** set the printMode via a string
@details "none,summary,normal, verbose"*/
    void setPrintMode(const std::string& level);
    /** set the warning mode to a specific level via a string
@details "none,important,normal"*/
    void setWarnMode(const std::string& level);
    /** set the case matching mode
@details can be "exact,  capital, or any  capital checks a few possible matches for capitalization
*/
    void setDefaultMatchType(const std::string& matchType);
    /** @brief enumeration describing how the matching should be done
     */
    enum class MatchType {
        STRICT_CASE_MATCH,  //!< match only the cases given
        CAPITAL_CASE_MATCH,  //!< match where the first letter can be either case, or all lower
                             //!< case, or all capitals
        ANY_CASE_MATCH,  //!< match where any letter can be any case

    };

    /// Mathematical constant pi used by the file readers.
    constexpr double PI = 3.141592653589793;
    extern MatchType defMatchType;  //!< control for how names are matches in the xm
}  // namespace readerConfig

/** @brief defined flags for the ReaderInfo*/
enum ReaderFlags {
    IGNORE_STEP_UP_TRANSFORMER = 1,  //!< ignore any step up transformer definitions
    ASSUME_POWERFLOW_ONLY =
        4,  //!< specify that some object construction may assume it will never be used for dynamics
    USE_BUS_VOLTAGE_TARGETS =
        5,  //!< use the bus voltage specification instead of generator VG targets
    NO_GENERATOR_BUS_VOLTAGE_RESET =
        USE_BUS_VOLTAGE_TARGETS,  //!< legacy alias for USE_BUS_VOLTAGE_TARGETS
    USE_GENERATOR_VOLTAGE_TARGETS =
        6,  //!< opt in to local RAW generator VS targets; bus-target flag takes precedence

};

/// Load a simulation from an XML input file, optionally sharing the reader's settings.
std::unique_ptr<GridDynSimulation> readSimXMLFile(const std::string& fileName,
                                                  ReaderInfo* readerInfoPtr = nullptr);

/// Apply the named reader flags to the supplied reader options.
void addFlags(BasicReaderInfo& bri, const std::string& flags);

/** Load a case or model file into the destination.
 * @throws FileOperationError when the file cannot be accessed or its format is unsupported.
 */
void loadFile(std::unique_ptr<GridDynSimulation>& gds,
              const std::string& fileName,
              ReaderInfo* readerInf = nullptr,
              const std::string& ext = "");

/** Load a case or model file into the destination.
 * @throws FileOperationError when the file cannot be accessed or its format is unsupported.
 */
void loadFile(CoreObject* parentObject,
              const std::string& fileName,
              ReaderInfo* readerInf = nullptr,
              std::string ext = "");

/// Expand a GridDyn archive and load the contained model file into the parent.
void loadGdz(CoreObject* parentObject, const std::string& fileName, ReaderInfo& ReaderInformation);

/// Read an IEEE common-format network case into the parent object.
void loadCdf(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);

/// Read a PSP network case into the parent object.
void loadPsp(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);
/// Read a legacy PTI network case into the parent object.
void loadPti(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);

/// Read a PSS/E RAW network case and create static network components.
void loadRaw(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);

/** Import PowerWorld AUX static power-flow network DATA sections.
 *  This can create a network or supplement one already loaded.
 */
void loadAux(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);

/** Named PowerWorld object whose numeric ID can be referenced by other AUX rows. */
struct AuxNamedRecord {
    int mNumber = 0;  //!< Numeric identifier of the named AUX record.
    std::string mName;  //!< Display name of the AUX record.
};

/// PowerWorld substation identifier, name, and optional geographic coordinates.
struct AuxSubstationRecord {
    int mNumber = 0;  //!< Numeric substation identifier used by related AUX rows.
    std::string mName;  //!< Display name of the substation.
    std::optional<double> mLatitude;  //!< Latitude in degrees, when supplied.
    std::optional<double> mLongitude;  //!< Longitude in degrees, when supplied.
};

/** Geographic and organizational references from an AUX Bus row. */
struct AuxBusMetadata {
    int mBusNumber = 0;  //!< Bus number referenced by the metadata record.
    int mAreaNumber = 0;  //!< Assigned area number.
    int mZoneNumber = 0;  //!< Assigned zone number.
    int mOwnerNumber = 0;  //!< Assigned owner number.
    int mSubstationNumber = 0;  //!< Assigned substation number.
    int mBalancingAuthorityNumber = 0;  //!< Assigned balancing authority number.
    std::optional<double> mLatitude;  //!< Bus latitude in degrees, when available.
    std::optional<double> mLongitude;  //!< Bus longitude in degrees, when available.
};

/** Metadata that does not have a direct GridDyn simulation object. */
struct AuxCaseMetadata {
    std::unordered_map<int, AuxNamedRecord>
        mOwners;  //!< Owner records keyed by their PowerWorld numeric identifiers.
    std::unordered_map<int, AuxNamedRecord>
        mZones;  //!< Zone records keyed by their PowerWorld numeric identifiers.
    std::unordered_map<int, AuxNamedRecord>
        mBalancingAuthorities;  //!< Balancing authority records keyed by identifier.
    std::unordered_map<int, AuxSubstationRecord>
        mSubstations;  //!< Substation records keyed by identifier.
    std::unordered_map<int, AuxBusMetadata> mBuses;  //!< Bus metadata keyed by bus number.
    std::vector<std::string> mSuperAreas;  //!< Superarea data retained from the input case.
};

/** Read PowerWorld case hierarchy and bus assignments without changing a simulation. */
[[nodiscard]] AuxCaseMetadata readAuxCaseMetadata(const std::string& fileName);

/// Read PSS/E DYR records and attach dynamic models to the loaded network.
void loadDyr(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);
/// Read PSLF DYD dynamic model records and apply them to the loaded network.
void loadDyd(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);
/// Read a PSLF EPC network case into the parent object.
void loadEpc(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);
/// Read a PSS/E SAV network case into the parent object.
void loadSav(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions = defInfo);

// wrapper function to detect m file format for matpower or PSAT
/// Detect the MATLAB case format and load the corresponding MATPOWER or PSAT network.
void loadMatlabFile(CoreObject* parentObject,
                    const std::string& fileName,
                    const BasicReaderInfo& readerOptions = defInfo);

/** Export a static AC network as a PYPOWER version-2 Python case. */
bool savePyPowerCase(const CoreObject* parentObject,
                     const std::string& fileName,
                     stringVec* warnings = nullptr);

/** Export a static AC network as a MATPOWER version-2 case. */
bool saveMatPowerCase(const CoreObject* parentObject,
                      const std::string& fileName,
                      stringVec* warnings = nullptr);

/** Export a static AC network as a normalized PSS/E RAW version-33 case. */
bool saveRawCase(const CoreObject* parentObject,
                 const std::string& fileName,
                 stringVec* warnings = nullptr);

/** Return whether the filename extension selects a supported network case writer. */
bool isNetworkCaseOutputFile(const std::string& fileName);

/** Export a static AC network using the writer selected by the filename extension. */
bool saveNetworkCaseByExtension(const CoreObject* parentObject,
                                const std::string& fileName,
                                stringVec* warnings = nullptr);

/// Load supported CSV model records, optionally selecting a specific object type.
void loadCsv(CoreObject* parentObject,
             const std::string& fileName,
             ReaderInfo& readerInformation,
             const std::string& objectName = "");

/** function sets a parameter in an object
@param[in] label the name to be printed if there is a problem
@param[in] obj  the object to change the parameter of
@param[in] param a GridParameter definition
@return 0 if successful (-1) if the setting failed
*/
int setObjectParameter(const std::string& label, CoreObject* obj, GridParameter& param) noexcept;

void addToParent(CoreObject* objectToAdd, CoreObject* parentObject);
/** @brief attempt to add to a parent object with renaming sequence*/
void addToParentWithRename(CoreObject* objectToAdd, CoreObject* parentObject);

}  // namespace griddyn
