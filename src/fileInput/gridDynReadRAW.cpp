/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/CoreOwningPtr.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/string_viewConversion.h"
#include "griddyn/Generator.h"
#include "griddyn/GridArea.h"
#include "griddyn/GridBus.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/Link.h"
#include "griddyn/Load.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/links/RawDcLine.h"
#include "griddyn/links/ThreeWindingTransformer.h"
#include "griddyn/loads/Svd.h"
#include "griddyn/primary/AcBus.h"
#include "lccDcReader.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <compare>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace griddyn {
using gmlc::utilities::convertToUpperCase;
using gmlc::utilities::numeric_conversion;
using gmlc::utilities::stringVector;
using gmlc::utilities::stringOps::removeQuotes;
using gmlc::utilities::stringOps::splitline;
using gmlc::utilities::stringOps::splitlineQuotes;
using gmlc::utilities::stringOps::trim;
using gmlc::utilities::stringOps::trimString;
using units::deg;
using units::MVAR;
using units::MW;
using units::rad;

/// Tap or phase-shift breakpoints and corresponding impedance correction factors.
using ImpedanceCorrectionTable = std::vector<std::pair<double, double>>;
/// Impedance correction tables indexed by their RAW table number.
using ImpedanceCorrectionTables = std::unordered_map<int, ImpedanceCorrectionTable>;

namespace {
    struct RawPreparseData {
        ImpedanceCorrectionTables mImpedanceCorrectionTables;
        std::unordered_map<int, GridArea*> mAreas;
    };

    struct RawContinuousShuntBank {
        loads::Svd* mShunt;
        double mInitial;
        std::vector<loads::Svd::ContinuousBank> mBanks;
    };

    using RawContinuousShuntBanks = std::unordered_map<int, RawContinuousShuntBank>;
}  // namespace

static double correctionFactor(const ImpedanceCorrectionTables& tables, int tableId, double tap)
{
    const auto table = tables.find(tableId);
    if ((tableId == 0) || (table == tables.end()) || table->second.empty()) {
        return 1.0;
    }
    const auto& points = table->second;
    if (tap <= points.front().first) {
        return points.front().second;
    }
    if (tap >= points.back().first) {
        return points.back().second;
    }
    const auto upper =
        std::lower_bound(points.begin(), points.end(), tap, [](const auto& point, double value) {
            return point.first < value;
        });
    if (upper == points.begin()) {
        return upper->second;
    }
    const auto lower = std::prev(upper);
    if (upper->first == lower->first) {
        return upper->second;
    }
    const auto fraction = (tap - lower->first) / (upper->first - lower->first);
    return lower->second + (fraction * (upper->second - lower->second));
}

/**
 * Convert the PSS/E transformer magnetizing fields to GridDyn's system-base
 * terminal admittance convention, Y = G + jB.
 *
 * CM=1 stores MAG1/MAG2 directly as G/B in per unit on the system base.
 * CM=2 stores no-load loss in watts and excitation-current magnitude in per
 * unit.  The latter gives |Y|, so the susceptance follows from
 * B = sqrt(|Y|^2 - G^2).  CM is a representation code, not a winding-side
 * selector; PSS/E and the open PowerModels/ANDES readers place this result on
 * the first (I-side) winding.
 */
static std::pair<double, double> rawMagnetizingAdmittance(CoreObject* parentObject,
                                                          int magnetizingCode,
                                                          double mag1,
                                                          double mag2,
                                                          double systemBaseMVA)
{
    if (magnetizingCode == 1) {
        return {mag1, mag2};
    }
    if (magnetizingCode == 2) {
        if (systemBaseMVA <= 0.0) {
            parentObject->log(
                parentObject,
                PrintLevel::WARNING,
                "cannot convert transformer CM=2 magnetizing data with a non-positive system base");
            return {0.0, 0.0};
        }

        // MAG1 is watts at nominal voltage.  With systemBaseMVA in MW,
        // G(pu) = MAG1(W) / (systemBaseMVA(MVA) * 1e6).
        const auto conductance = mag1 / (systemBaseMVA * 1.0e6);
        // MAG2 is the excitation-current magnitude in pu.  On the system
        // base this is the magnitude of the magnetizing admittance.
        const auto admittanceMagnitude = std::abs(mag2);
        const auto susceptanceSquared =
            (admittanceMagnitude * admittanceMagnitude) - (conductance * conductance);
        if (susceptanceSquared < 0.0) {
            parentObject->log(
                parentObject,
                PrintLevel::WARNING,
                "transformer CM=2 magnetizing data has |Y| less than G; setting B to zero");
        }
        // CM=2 gives a magnitude, so PSS/E's conventional positive result is
        // retained.  CM=1 remains able to carry either susceptance sign.
        return {conductance, std::sqrt(std::max(0.0, susceptanceSquared))};
    }

    if ((mag1 != 0.0) || (mag2 != 0.0)) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "unsupported transformer magnetizing code " +
                              std::to_string(magnetizingCode) + "; ignoring nonzero MAG1/MAG2");
    }
    return {0.0, 0.0};
}

static ImpedanceCorrectionTables readImpedanceCorrectionTables(const std::string& fileName,
                                                               int rawVersion)
{
    ImpedanceCorrectionTables tables;
    auto file = openInputFile(fileName);
    std::string line;
    bool inCorrectionSection = false;
    int currentTableId = 0;
    while (std::getline(file, line)) {
        if (!inCorrectionSection) {
            inCorrectionSection = line.contains("BEGIN IMPEDANCE CORRECTION DATA") ||
                line.contains("BEGIN IMPEDANCE CORRECTION TABLE DATA");
            continue;
        }
        trimString(line);
        if (line.empty()) {
            continue;
        }
        if (line[0] == '0' && convertToUpperCase(line).contains("END")) {
            break;
        }
        const auto fields = splitline(line);
        if (fields.size() < 2) {
            continue;
        }
        const auto firstField = trim(fields[0]);
        const auto isTableId = firstField.find_first_of(".eE") == std::string_view::npos;
        size_t firstPoint = 0;
        if (isTableId) {
            currentTableId = numeric_conversion<int>(firstField, 0);
            firstPoint = 1;
        }
        if (currentTableId == 0) {
            continue;
        }
        auto& points = tables[currentTableId];
        // Through RAW v34 each point is T,F. RAW v35 extends F to a complex
        // value encoded as T,Re(F),Im(F). Continuation cards omit the table id.
        const size_t fieldStride = (rawVersion >= 35) ? 3U : 2U;
        for (size_t ii = firstPoint; ii + 1 < fields.size(); ii += fieldStride) {
            const auto tap = numeric_conversion<double>(fields[ii], 0.0);
            const auto factor = numeric_conversion<double>(fields[ii + 1], 1.0);
            const auto imaginary = (fieldStride == 3U && ii + 2 < fields.size()) ?
                numeric_conversion<double>(fields[ii + 2], 0.0) :
                0.0;
            // PSS/E pads incomplete table cards with a zero triple. It is not
            // a table point; retaining it duplicates T=0 with factor zero.
            if ((tap != 0.0) || (factor != 0.0) || (imaginary != 0.0)) {
                points.emplace_back(tap, factor);
            }
        }
    }
    for (auto& [tableId, points] : tables) {
        std::sort(points.begin(), points.end(), [](const auto& left, const auto& right) {
            return left.first < right.first;
        });
    }
    return tables;
}

static bool isRawAreaSectionHeader(const std::string& line)
{
    const auto upperLine = convertToUpperCase(line);
    return upperLine.contains("BEGIN AREA DATA") ||
        upperLine.contains("BEGIN AREA INTERCHANGE DATA");
}

static std::unordered_map<int, GridArea*>
    readRawAreaDefinitions(CoreObject* parentObject,
                           const std::string& fileName,
                           const BasicReaderInfo& readerOptions)
{
    std::unordered_map<int, GridArea*> areas;
    auto file = openInputFile(fileName);
    std::string line;
    bool inAreaSection = false;

    while (std::getline(file, line)) {
        if (!inAreaSection) {
            inAreaSection = isRawAreaSectionHeader(line);
            continue;
        }

        trimString(line);
        if (line.empty() || line.starts_with("@!")) {
            continue;
        }
        if (line[0] == '0') {
            break;
        }

        const auto fields = splitlineQuotes(line);
        if (fields.empty()) {
            continue;
        }

        const auto areaId = numeric_conversion<int>(fields[0], 0);
        if ((areaId <= 0) || areas.contains(areaId)) {
            continue;
        }

        std::string areaName;
        if (fields.size() > 4) {
            areaName = trim(removeQuotes(fields[4]));
        }
        if (areaName.empty()) {
            areaName = "AREA_" + std::to_string(areaId);
        }
        if (!readerOptions.prefix.empty()) {
            areaName.insert(0, readerOptions.prefix);
            areaName.insert(readerOptions.prefix.size(), 1, '_');
        }

        auto* area = new GridArea(areaName);
        area->setUserID(static_cast<index_t>(areaId));
        if (fields.size() > 1) {
            const auto slackBusField = trim(fields[1]);
            const bool quotedBusName = slackBusField.size() >= 2 &&
                ((slackBusField.front() == '\'' && slackBusField.back() == '\'') ||
                 (slackBusField.front() == '"' && slackBusField.back() == '"'));
            if (quotedBusName) {
                area->set("interchangeslackbus", slackBusField);
            } else {
                const auto slackBusID = numeric_conversion<double>(slackBusField, kNullVal);
                if (slackBusID != kNullVal) {
                    area->set("interchangeslackbus", slackBusID);
                } else if (!slackBusField.empty()) {
                    area->set("interchangeslackbus", slackBusField);
                }
            }
        }
        if (fields.size() > 2) {
            const auto scheduledMW = numeric_conversion<double>(fields[2], kNullVal);
            if (scheduledMW != kNullVal) {
                area->setScheduledNetInterchangeMW(scheduledMW);
            }
        }
        if (fields.size() > 3) {
            const auto toleranceMW = numeric_conversion<double>(fields[3], kNullVal);
            if (toleranceMW != kNullVal) {
                area->setInterchangeToleranceMW(toleranceMW);
            }
        }
        try {
            parentObject->add(area);
        }
        catch (const ObjectAddFailure&) {
            addToParentWithRename(area, parentObject);
        }
        areas.emplace(areaId, area);
    }

    return areas;
}

static RawPreparseData preparseRawFile(CoreObject* parentObject,
                                       const std::string& fileName,
                                       const BasicReaderInfo& readerOptions)
{
    RawPreparseData preparseData;
    preparseData.mImpedanceCorrectionTables =
        readImpedanceCorrectionTables(fileName, readerOptions.version);
    preparseData.mAreas = readRawAreaDefinitions(parentObject, fileName, readerOptions);
    return preparseData;
}

static int getPSSversion(const std::string& line);
static int rawReadBus(GridBus* bus, const std::string& line, BasicReaderInfo& opt);
static void rawReadLoad(GridLoad* loadObject, const std::string& line, BasicReaderInfo& opt);
static void rawReadFixedShunt(GridLoad* loadObject, const std::string& line, BasicReaderInfo& opt);
static void rawReadGen(Generator* gen,
                       const std::string& line,
                       BasicReaderInfo& opt,
                       std::unordered_map<int, Generator*>& remoteControllers,
                       std::unordered_map<int, std::vector<Generator*>>& remoteControllerGroups,
                       std::unordered_map<int, double>& localVoltageTargets);
static void rawReadBranch(CoreObject* parentObject,
                          const std::string& line,
                          std::vector<GridBus*>& busList,
                          BasicReaderInfo& opt);
static int rawReadTX(CoreObject* parentObject,
                     stringVec& txlines,
                     std::vector<GridBus*>& busList,
                     BasicReaderInfo& opt,
                     const ImpedanceCorrectionTables& correctionTables);
static void rawReadThreeWindingTransformer(CoreObject* parentObject,
                                           const stringVec& header,
                                           const stringVec& impedance,
                                           const std::array<stringVec, 3>& windings,
                                           std::vector<GridBus*>& busList,
                                           BasicReaderInfo& opt,
                                           const ImpedanceCorrectionTables& correctionTables)
{
    const auto busNumber1 = parseIntegerField<int>(header[0]).valueOr(0);
    const auto busNumber2 = parseIntegerField<int>(header[1]).valueOr(0);
    const auto busNumber3 = parseIntegerField<int>(header[2]).valueOr(0);
    if ((busNumber1 <= 0) || (busNumber2 <= 0) || (busNumber3 <= 0) ||
        (std::cmp_greater_equal(static_cast<size_t>(busNumber1), busList.size())) ||
        (std::cmp_greater_equal(static_cast<size_t>(busNumber2), busList.size())) ||
        (std::cmp_greater_equal(static_cast<size_t>(busNumber3), busList.size()) ||
         (busList[busNumber1] == nullptr) || (busList[busNumber2] == nullptr) ||
         (busList[busNumber3] == nullptr))) {
        throw std::runtime_error("invalid three-winding transformer bus");
    }

    const auto circuit = trim(removeQuotes(header[3]));
    auto name = std::string{"tx3_"} + std::to_string(busNumber1) + '_' +
        std::to_string(busNumber2) + '_' + std::to_string(busNumber3) + '_' + circuit;
    // Some RAW section readers present the final transformer record twice.
    // Avoid adding a duplicate parallel three-leg network for that replay.
    if (parentObject->find(name + "_w1-2") != nullptr) {
        return;
    }
    auto* starBus = new AcBus(name + "_star");
    starBus->set("basepower", opt.base);
    starBus->set("basevoltage", 1.0, units::kV);
    starBus->setVoltageAngle(numeric_conversion<double>(impedance[9], 1.0),
                             units::convert(numeric_conversion<double>(impedance[10], 0.0),
                                            deg,
                                            units::rad));

    // Some exporters expand a three-winding transformer into three branches
    // around an explicit 1 kV star bus in other formats.  In RAW, that bus is
    // implicit, but the same identifier can still appear in the winding
    // control-bus fields and in records such as switched shunts.  Preserve
    // that association only when all three windings agree, have no active
    // control mode, and the identifier is not an explicit RAW bus.
    const size_t windingControlCodeIndex = (opt.version >= 35) ? 15U : 6U;
    const size_t windingControlBusIndex = (opt.version >= 35) ? 16U : 7U;
    int starBusNumber = 0;
    if ((windings[0].size() > windingControlBusIndex) &&
        (windings[1].size() > windingControlBusIndex) &&
        (windings[2].size() > windingControlBusIndex)) {
        const int candidate = numeric_conversion<int>(windings[0][windingControlBusIndex], 0);
        const bool sameControlBus = (candidate > 0) &&
            (candidate == numeric_conversion<int>(windings[1][windingControlBusIndex], 0)) &&
            (candidate == numeric_conversion<int>(windings[2][windingControlBusIndex], 0));
        const bool noActiveControl =
            (numeric_conversion<int>(windings[0][windingControlCodeIndex], 0) == 0) &&
            (numeric_conversion<int>(windings[1][windingControlCodeIndex], 0) == 0) &&
            (numeric_conversion<int>(windings[2][windingControlCodeIndex], 0) == 0);
        const bool isImplicitBus = sameControlBus && noActiveControl &&
            (std::cmp_greater_equal(static_cast<size_t>(candidate), busList.size()) ||
             (busList[candidate] == nullptr));
        if (isImplicitBus) {
            starBusNumber = candidate;
        }
    }
    if (starBusNumber > 0) {
        if (std::cmp_greater_equal(static_cast<size_t>(starBusNumber), busList.size())) {
            busList.resize(static_cast<size_t>(starBusNumber) + 1, nullptr);
        }
        starBus->setUserID(starBusNumber);
        busList[starBusNumber] = starBus;
    }
    addToParentWithRename(starBus, parentObject);

    // PSS/E stores the three pairwise leakage impedances.  Convert their
    // equivalent delta into the star legs used by ThreeWindingTransformer.
    std::array<double, 3> resistance{numeric_conversion<double>(impedance[0], 0.0),
                                     numeric_conversion<double>(impedance[3], 0.0),
                                     numeric_conversion<double>(impedance[6], 0.0)};
    std::array<double, 3> reactance{numeric_conversion<double>(impedance[1], 0.0),
                                    numeric_conversion<double>(impedance[4], 0.0),
                                    numeric_conversion<double>(impedance[7], 0.0)};
    const std::array<double, 3> windingBase{numeric_conversion<double>(impedance[2], opt.base),
                                            numeric_conversion<double>(impedance[5], opt.base),
                                            numeric_conversion<double>(impedance[8], opt.base)};
    const std::array<GridBus*, 3> exterior{busList[busNumber1],
                                           busList[busNumber2],
                                           busList[busNumber3]};
    const auto impedanceCode = numeric_conversion<int>(header[5], 1);
    const auto magnetizingAdmittance =
        rawMagnetizingAdmittance(parentObject,
                                 numeric_conversion<int>(header[6], 1),
                                 numeric_conversion<double>(header[7], 0.0),
                                 numeric_conversion<double>(header[8], 0.0),
                                 opt.base);
    for (size_t ii = 0; ii < 3; ++ii) {
        if (impedanceCode == 2) {
            if (windingBase[ii] > 0.0) {
                const auto nominalVoltage = numeric_conversion<double>(windings[ii][1], 0.0);
                const auto busBaseVoltage = exterior[ii]->get("basevoltage");
                const auto voltageScale = (nominalVoltage > 0.0 && busBaseVoltage > 0.0) ?
                    nominalVoltage / busBaseVoltage :
                    1.0;
                const auto impedanceScale =
                    opt.base / windingBase[ii] * voltageScale * voltageScale;
                resistance[ii] *= impedanceScale;
                reactance[ii] *= impedanceScale;
            }
        } else if (impedanceCode == 3) {
            // CZ=3 uses load loss in W and impedance magnitude on winding base.
            if (windingBase[ii] > 0.0) {
                resistance[ii] /= windingBase[ii] * 1.0e6;
                reactance[ii] = std::sqrt(
                    std::max((reactance[ii] * reactance[ii]) - (resistance[ii] * resistance[ii]),
                             0.0));
                const auto nominalVoltage = numeric_conversion<double>(windings[ii][1], 0.0);
                const auto busBaseVoltage = exterior[ii]->get("basevoltage");
                const auto voltageScale = (nominalVoltage > 0.0 && busBaseVoltage > 0.0) ?
                    nominalVoltage / busBaseVoltage :
                    1.0;
                const auto impedanceScale =
                    opt.base / windingBase[ii] * voltageScale * voltageScale;
                resistance[ii] *= impedanceScale;
                reactance[ii] *= impedanceScale;
            }
        }
    }
    std::array<double, 3> starResistance{(resistance[0] + resistance[2] - resistance[1]) / 2.0,
                                         (resistance[0] + resistance[1] - resistance[2]) / 2.0,
                                         (resistance[1] + resistance[2] - resistance[0]) / 2.0};
    std::array<double, 3> starReactance{(reactance[0] + reactance[2] - reactance[1]) / 2.0,
                                        (reactance[0] + reactance[1] - reactance[2]) / 2.0,
                                        (reactance[1] + reactance[2] - reactance[0]) / 2.0};
    const size_t windingTableIndex = (opt.version >= 35) ? 23U : 13U;
    const auto impedanceCorrection =
        correctionFactor(correctionTables,
                         numeric_conversion<int>(windings[0][windingTableIndex], 0),
                         numeric_conversion<double>(windings[0][2], 0.0));
    starResistance[0] *= impedanceCorrection;
    starReactance[0] *= impedanceCorrection;
    const auto tapCode = numeric_conversion<int>(header[4], 1);
    for (size_t ii = 0; ii < 3; ++ii) {
        auto tap = numeric_conversion<double>(windings[ii][0], 1.0);
        if (tap == 0.0) {
            tap = 1.0;
        }
        const auto busBaseVoltage = exterior[ii]->get("basevoltage");
        if ((tapCode == 2) && (busBaseVoltage > 0.0)) {
            // WINDV is in kV for CW=2.
            tap /= busBaseVoltage;
        } else if (tapCode == 3) {
            // WINDV is per-unit on the nominal winding voltage for CW=3.
            const auto nominalVoltage = numeric_conversion<double>(windings[ii][1], 0.0);
            if ((nominalVoltage > 0.0) && (busBaseVoltage > 0.0)) {
                tap *= nominalVoltage / busBaseVoltage;
            }
        }
        auto* leg = new AcLine(name + "_w" + std::to_string(ii + 1));
        leg->set("basepower", opt.base);
        leg->updateBus(exterior[ii], 1);
        leg->updateBus(starBus, 2);
        leg->set("r", starResistance[ii]);
        leg->set("x", starReactance[ii]);
        leg->set("tap", tap);
        leg->set("tapangle", numeric_conversion<double>(windings[ii][2], 0.0), deg);
        leg->set("ratinga", numeric_conversion<double>(windings[ii][3], 0.0), MW);
        leg->set("ratingb", numeric_conversion<double>(windings[ii][4], 0.0), MW);
        leg->set("ratingc", numeric_conversion<double>(windings[ii][5], 0.0), MW);
        if (ii == 0) {
            // MAG1/MAG2 are on the I-side winding.  Use endpoint fields so
            // the fixed shunt is not incorrectly split across the star leg.
            leg->set("g1", magnetizingAdmittance.first);
            leg->set("b1", magnetizingAdmittance.second);
        }
        const auto status = numeric_conversion<int>(header[11], 1);
        const bool windingOutOfService = (status == 0) || ((status == 2) && (ii == 1)) ||
            ((status == 3) && (ii == 2)) || ((status == 4) && (ii == 0));
        if (windingOutOfService) {
            leg->disable();
        }
        addToParentWithRename(leg, getReaderLinkParent(parentObject, leg));
    }
}

static int rawReadTxV33(CoreObject* parentObject,
                        stringVec& txlines,
                        std::vector<GridBus*>& busList,
                        BasicReaderInfo& opt,
                        const ImpedanceCorrectionTables& correctionTables);

static bool rawReadSwitchedShunt(CoreObject* parentObject,
                                 const std::string& line,
                                 std::vector<GridBus*>& busList,
                                 BasicReaderInfo& opt,
                                 std::unordered_map<int, loads::Svd*>& remoteControllers,
                                 RawContinuousShuntBanks& continuousBanks);
static void rawReadTXadj(CoreObject* parentObject,
                         const std::string& line,
                         std::vector<GridBus*>& busList,
                         BasicReaderInfo& opt);

static void rawReadTwoTerminalDc(CoreObject* parentObject,
                                 const std::array<std::string, 3>& records,
                                 const std::vector<GridBus*>& busList,
                                 index_t sequence,
                                 double basePower);
static void rawReadVscDc(CoreObject* parentObject,
                         const std::array<std::string, 3>& records,
                         const std::vector<GridBus*>& busList,
                         index_t sequence,
                         std::unordered_set<int>& voltageControlledBuses);

// static int rawReadDCLine(CoreObject* parentObject,
//                          stringVec& txlines,
//                          std::vector<GridBus*>& busList,
//                          BasicReaderInfo& opt);

namespace {
    enum class SectionType : std::uint8_t {
        UNKNOWN,
        PREPARSED,
        UNSUPPORTED,
        BUS,
        BRANCH,
        LOAD,
        FIXED_SHUNT,
        GENERATOR,
        TX,
        SWITCHED_SHUNT,
        TXADJ,
        TWO_TERMINAL_DC,
        VSC_DC,
        INTER_AREA_TRANSFER
    };
}  // namespace

// get the basic busFactory
static TypeFactory<GridBus>* gBusfactory = nullptr;

// get the basic load Factory
static TypeFactory<GridLoad>* gLdfactory = nullptr;
// get the basic Link Factory
static ChildTypeFactory<AcLine, Link>* gLinkfactory = nullptr;
// get the basic Generator Factory
static TypeFactory<Generator>* gGenfactory = nullptr;

static const std::pair<std::string_view, SectionType>* findRawSection(const std::string& line);
static std::size_t skipRawSection(std::ifstream& file, std::string& line, bool& moreSections);
static bool isRawSectionHeader(const std::string& line);
static std::string rawSectionLabel(const std::string& line);

static bool checkNextLine(std::ifstream& file, std::string& nextLine)
{
    while (std::getline(file, nextLine)) {
        trimString(nextLine);
        // PSS/E v35 may emit field-definition cards before the records in a
        // section. They begin with @! and are not data cards.
        if (nextLine.empty() || nextLine.starts_with("@!")) {
            continue;
        }
        return (nextLine[0] != '0');
    }
    return false;
}

template<class Integer>
static NumericParseResult<Integer> parseRawBusNumber(std::string_view field)
{
    field = gmlc::utilities::string_viewOps::trim(field);
    if (field.starts_with('+') && !field.substr(1).starts_with('-')) {
        field.remove_prefix(1);
    }
    return parseIntegerToken<Integer>(field);
}

static GridBus* findBus(const std::vector<GridBus*>& busList, std::string_view line)
{
    const auto index = parseRawBusNumber<std::size_t>(line.substr(0, line.find(',')));
    if (!index || index.value == 0 || index.value >= busList.size()) {
        return nullptr;
    }
    return busList[index.value];
}

static void readRawBusSection(CoreObject* parentObject,
                              std::ifstream& file,
                              std::string& line,
                              std::vector<GridBus*>& busList,
                              BasicReaderInfo& opt,
                              const std::unordered_map<int, GridArea*>& areas,
                              std::size_t& busCount)
{
    while (checkNextLine(file, line)) {
        const auto busField = std::string_view{line}.substr(0, line.find(','));
        const auto parsed = parseRawBusNumber<index_t>(busField);
        if (!parsed || parsed.value <= 0 || parsed.value >= 100000000) {
            std::cerr << "Invalid RAW bus number '" << busField << "'\n";
            continue;
        }

        const auto index = parsed.value;
        if (std::cmp_greater_equal(index, busList.size())) {
            busList.resize((2 * index) + 1, nullptr);
        }
        if (busList[index] == nullptr) {
            busList[index] = gBusfactory->makeTypeObject();
            busList[index]->set("basepower", opt.base);
            busList[index]->setUserID(index);

            const auto areaId = rawReadBus(busList[index], line, opt);
            auto* busParent = parentObject;
            if (const auto area = areas.find(areaId); area != areas.end()) {
                busParent = area->second;
            }
            auto* tobj = parentObject->find(busList[index]->getName());
            if (tobj == nullptr) {
                busParent->add(busList[index]);
            } else {
                const auto prevName = busList[index]->getName();
                busList[index]->setName(prevName + '_' +
                                        std::to_string(busList[index]->getInt("basevoltage")));
                try {
                    busParent->add(busList[index]);
                }
                catch (const ObjectAddFailure&) {
                    busList[index]->setName(prevName);
                    addToParentWithRename(busList[index], busParent);
                }
            }
            ++busCount;
        } else {
            std::cerr << "Invalid bus code " << index << '\n';
        }
    }
}

static void loadRawFactories()
{
    if (gBusfactory == nullptr) {
        // get the basic busFactory
        gBusfactory = static_cast<decltype(gBusfactory)>(
            CoreObjectFactory::instance()->getFactory("bus")->getFactory(""));

        // get the basic load Factory
        gLdfactory = static_cast<decltype(gLdfactory)>(
            CoreObjectFactory::instance()->getFactory("load")->getFactory(""));

        // get the basic load Factory
        gGenfactory = static_cast<decltype(gGenfactory)>(
            CoreObjectFactory::instance()->getFactory("generator")->getFactory(""));
        // get the basic link Factory
        gLinkfactory = static_cast<decltype(gLinkfactory)>(
            CoreObjectFactory::instance()->getFactory("link")->getFactory(""));
    }
}

static bool readRawCaseHeader(std::ifstream& file,
                              CoreObject* parentObject,
                              BasicReaderInfo& readerOptions,
                              std::string& line)
{
    if (!std::getline(file, line)) {
        return true;
    }
    // PSS/E v35 writes an @!IC field-definition card before the actual
    // case-identification record.
    if (line.starts_with("@!IC") && !std::getline(file, line)) {
        return false;
    }

    const auto fields = splitlineQuotes(line);
    if (fields.size() >= 6) {
        readerOptions.base = numeric_conversion<double>(fields[1], 100.0);
        readerOptions.version = numeric_conversion<int>(fields[2], 0);
        readerOptions.basefreq = numeric_conversion<double>(fields[5], 60.0);
    }
    if (readerOptions.base != 100.0) {
        parentObject->set("basepower", readerOptions.base);
    }
    if (readerOptions.basefreq != 60.0) {
        parentObject->set("basefreq", readerOptions.basefreq);
    }
    if (readerOptions.version == 0) {
        readerOptions.version = getPSSversion(line);
    }
    return true;
}

static void readRawCaseDescription(std::ifstream& file,
                                   CoreObject* parentObject,
                                   const BasicReaderInfo& readerOptions,
                                   std::string& line,
                                   bool& busSectionHeaderFound)
{
    if (std::getline(file, line)) {
        const auto pos = line.find_first_of(',');
        auto caseName = line.substr(0, pos);
        trimString(caseName);
        parentObject->setName(caseName);
    }
    std::string description = line;
    // get the second comment line and ignore it
    std::getline(file, line);
    description = description + '\n' + line;
    // set the case description
    parentObject->setDescription(description);

    // PSS/E v35 RAW files can include a system-wide-data block between the
    // two comment lines and the bus section.  Skip it through its explicit
    // bus-section marker before treating subsequent records as bus cards.
    if (readerOptions.version >= 35) {
        busSectionHeaderFound = false;
        while (!line.contains("BEGIN BUS DATA") && std::getline(file, line)) {
            trimString(line);
        }
        busSectionHeaderFound = line.contains("BEGIN BUS DATA");
    } else {
        // In RAW versions before 35, bus records begin immediately after the
        // case description and do not have an explicit section header.
        busSectionHeaderFound = true;
    }
}

static void readRawLoadSection(std::ifstream& file,
                               std::string& line,
                               std::vector<GridBus*>& busList,
                               BasicReaderInfo& opt)
{
    while (checkNextLine(file, line)) {
        auto* bus = findBus(busList, line);
        if (bus == nullptr) {
            std::cerr << "Invalid bus number for load " << line.substr(0, 30) << '\n';
            continue;
        }

        auto* loadObject = gLdfactory->makeTypeObject();
        bus->add(loadObject);
        rawReadLoad(loadObject, line, opt);
    }
}

// Keep the RAW section dispatch centralized: section boundaries and a few
// cross-section relationships are resolved while the stream is consumed.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void loadRaw(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions)
{
    auto file = openInputFile(fileName);
    std::string line;  // line storage
    std::string temp1;  // temporary storage for substrings
    std::vector<GridBus*> busList;
    // Track active remote voltage controllers so members of an IREG group can
    // be checked for a consistent voltage target and their RMPCT weights
    // normalized together after the generator section is read.
    std::unordered_map<int, Generator*> remoteControllers;
    std::unordered_map<int, std::vector<Generator*>> remoteControllerGroups;
    std::unordered_map<int, double> localVoltageTargets;
    std::unordered_map<int, std::vector<Generator*>> generatorsByTerminalBus;
    std::unordered_set<int> remoteTerminalBuses;
    std::unordered_map<int, loads::Svd*> remoteSwitchedShunts;
    RawContinuousShuntBanks continuousShuntBanks;
    std::vector<std::pair<std::string, std::size_t>> ignoredRawSections;
    std::size_t shuntsWithoutVoltageBand = 0;
    BasicReaderInfo readerOptionsCopy(readerOptions);
    auto& opt = readerOptionsCopy;
    Generator* gen;
    GridBus* bus;
    std::size_t busRecordCount = 0;
    bool busSectionHeaderFound = false;
    bool loadSectionSeen = false;
    bool generatorSectionSeen = false;
    bool branchSectionSeen = false;
    bool transformerSectionSeen = false;

    /*load up the factories*/
    loadRawFactories();
    /* Process the first line
    First card in file.

    Columns  2- 9   Date, in format DD/MM/state with leading zeros. If no date
            provided, use 0b/0b/0b where b is blank.
    Columns 11-30   Originator's name (A)
    Columns 32-37   MVA Base (F*)
    Columns 39-42   Year (I)
    Column  44      Season (S - Summer, W - Winter)
    Column  46-73   Case identification (A) */

    // reset all the object counters
    GridSimulation::resetObjectCounters();
    // get the base scenario information
    if (!readRawCaseHeader(file, parentObject, readerOptionsCopy, line)) {
        return;
    }
    const auto preparseData = preparseRawFile(parentObject, fileName, opt);
    const auto& impedanceCorrectionTables = preparseData.mImpedanceCorrectionTables;
    readRawCaseDescription(file, parentObject, opt, line, busSectionHeaderFound);
    // Bus data does not have a header but is always the first section.
    readRawBusSection(parentObject, file, line, busList, opt, preparseData.mAreas, busRecordCount);

    stringVec txlines;
    txlines.resize(5);
    int tline = 5;
    index_t dcLineSequence = 0;
    std::unordered_set<int> dcVoltageControlledBuses;

    bool moreSections = true;

    while (moreSections) {
        const auto* section = findRawSection(line);
        const auto currSection = (section != nullptr) ? section->second : SectionType::UNKNOWN;
        bool moreData = true;
        switch (currSection) {
            case SectionType::LOAD:
                loadSectionSeen = true;
                readRawLoadSection(file, line, busList, opt);
                break;
            case SectionType::GENERATOR:
                generatorSectionSeen = true;
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        bus = findBus(busList, line);
                        if (bus != nullptr) {
                            gen = gGenfactory->makeTypeObject();
                            bus->add(gen);
                            generatorsByTerminalBus[static_cast<int>(bus->getUserID())].push_back(
                                gen);
                            rawReadGen(gen,
                                       line,
                                       opt,
                                       remoteControllers,
                                       remoteControllerGroups,
                                       localVoltageTargets);
                        } else {
                            std::cerr << "Invalid bus number for generator " << line.substr(0, 30)
                                      << '\n';
                        }
                    } else {
                        moreData = false;
                    }
                }
                // RAW RegPerc sharing assigns one weight to each regulating
                // terminal bus (plant). Several machines at one terminal split
                // that bus's share;
                // otherwise a two-machine plant counts twice against a
                // one-machine plant regulating the same IREG target.
                for (const auto& groupEntry : remoteControllerGroups) {
                    std::unordered_map<index_t, size_t> machinesPerTerminal;
                    for (const auto* controller : groupEntry.second) {
                        ++machinesPerTerminal[controller->getParent()->getUserID()];
                    }
                    for (auto* controller : groupEntry.second) {
                        const auto count =
                            machinesPerTerminal[controller->getParent()->getUserID()];
                        controller->set("vcontrolfrac",
                                        controller->get("vcontrolfrac") /
                                            static_cast<double>(count));
                    }
                    // A generator installed at IREG can also participate in
                    // the same remote group. Its bus is one plant regardless
                    // of how many local machines it contains.
                    const auto localPlant = generatorsByTerminalBus.find(groupEntry.first);
                    if (localPlant != generatorsByTerminalBus.end()) {
                        const auto isLocalMember = [&groupEntry](const Generator* generator) {
                            return generator->isEnabled() &&
                                generator->checkFlag(LOCAL_VOLTAGE_CONTROL) &&
                                std::find(groupEntry.second.begin(),
                                          groupEntry.second.end(),
                                          generator) == groupEntry.second.end();
                        };
                        size_t localMachineCount = 0;
                        for (const auto* localGenerator : localPlant->second) {
                            if (isLocalMember(localGenerator)) {
                                ++localMachineCount;
                            }
                        }
                        if (localMachineCount > 1) {
                            for (auto* localGenerator : localPlant->second) {
                                if (isLocalMember(localGenerator)) {
                                    localGenerator->set("vcontrolfrac",
                                                        localGenerator->get("vcontrolfrac") /
                                                            static_cast<double>(localMachineCount));
                                }
                            }
                        }
                    }
                }
                remoteTerminalBuses.clear();
                for (auto& groupEntry : remoteControllerGroups) {
                    auto* controlBus = dynamic_cast<AcBus*>(parentObject->getRoot()->findByUserID(
                        "bus", static_cast<index_t>(groupEntry.first)));
                    if (controlBus == nullptr) {
                        continue;
                    }
                    for (const auto* controller : groupEntry.second) {
                        if (controller->checkFlag(REMOTE_VOLTAGE_CONTROL) &&
                            controller->getParent() != nullptr &&
                            controller->getParent() != controlBus) {
                            remoteTerminalBuses.insert(
                                static_cast<int>(controller->getParent()->getUserID()));
                        }
                    }
                }
                // An active remote regulator cannot also hold its own
                // terminal-bus voltage. Make those terminal bus magnitudes
                // unknown so the generator's Q state participates in the
                // local reactive balance and can affect its IREG voltage.
                // Units at a Q limit still have fixed Q, so their terminal
                // buses also need a reactive-balance equation. Retain the angle
                // reference if a remote controller is on the RAW swing bus;
                // AFIX is the voltage-free, angle-fixed form.
                for (const auto terminalBusId : remoteTerminalBuses) {
                    const auto terminalGenerators = generatorsByTerminalBus.find(terminalBusId);
                    if (terminalGenerators == generatorsByTerminalBus.end() ||
                        terminalGenerators->second.empty()) {
                        continue;
                    }
                    auto* terminalBus =
                        dynamic_cast<AcBus*>(terminalGenerators->second.front()->getParent());
                    if (terminalBus == nullptr) {
                        continue;
                    }
                    const auto busType = terminalBus->getBusType();
                    if (busType == static_cast<int>(GridBus::BusType::PV)) {
                        terminalBus->set("type", "pq");
                    } else if (busType == static_cast<int>(GridBus::BusType::SLK)) {
                        terminalBus->set("type", "afix");
                        terminalBus->set("dyntype", "fixangle");
                    }
                    for (auto* terminalGenerator : terminalGenerators->second) {
                        terminalGenerator->setFlag("local_voltage_control", false);
                    }
                }
                break;
            case SectionType::BRANCH:
                branchSectionSeen = true;
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        rawReadBranch(parentObject, line, busList, opt);
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::FIXED_SHUNT:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        bus = findBus(busList, line);
                        if (bus != nullptr) {
                            auto* loadObject = gLdfactory->makeTypeObject();
                            bus->add(loadObject);
                            rawReadFixedShunt(loadObject, line, opt);
                        } else {
                            std::cerr << "Invalid bus number for fixed shunt " << line.substr(0, 30)
                                      << '\n';
                        }
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::SWITCHED_SHUNT:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        if (rawReadSwitchedShunt(parentObject,
                                                 line,
                                                 busList,
                                                 opt,
                                                 remoteSwitchedShunts,
                                                 continuousShuntBanks)) {
                            ++shuntsWithoutVoltageBand;
                        }
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::TXADJ:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        rawReadTXadj(parentObject, line, busList, opt);
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::TX:
                transformerSectionSeen = true;

                while (moreData) {
                    if (tline == 5) {
                        if (checkNextLine(file, line)) {
                            txlines[0] = line;
                            std::getline(file, txlines[1]);
                            std::getline(file, txlines[2]);
                            std::getline(file, txlines[3]);
                            std::getline(file, txlines[4]);
                        } else {
                            moreData = false;
                        }
                    } else {
                        temp1 = txlines[4];
                        trimString(temp1);
                        if (temp1[0] == '0') {
                            moreData = false;
                            continue;
                        }
                        txlines[0] = temp1;
                        std::getline(file, txlines[1]);
                        std::getline(file, txlines[2]);
                        std::getline(file, txlines[3]);
                        std::getline(file, txlines[4]);
                    }
                    if (!moreData) {
                        break;
                    }
                    if (opt.version >= 33) {
                        tline = rawReadTxV33(
                            parentObject, txlines, busList, opt, impedanceCorrectionTables);
                    } else {
                        tline = rawReadTX(
                            parentObject, txlines, busList, opt, impedanceCorrectionTables);
                    }
                }
                break;
            case SectionType::TWO_TERMINAL_DC:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        std::array<std::string, 3> records{line, {}, {}};
                        if (!std::getline(file, records[1]) || !std::getline(file, records[2])) {
                            std::cerr << "Incomplete two-terminal DC record\n";
                            moreData = false;
                            moreSections = false;
                            continue;
                        }
                        trimString(records[1]);
                        trimString(records[2]);
                        if (records[1].empty() || records[2].empty() || records[1][0] == '0' ||
                            records[2][0] == '0') {
                            std::cerr << "Incomplete two-terminal DC record\n";
                            moreData = false;
                            continue;
                        }
                        rawReadTwoTerminalDc(
                            parentObject, records, busList, ++dcLineSequence, opt.base);
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::VSC_DC:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        std::array<std::string, 3> records{line, {}, {}};
                        if (!std::getline(file, records[1]) || !std::getline(file, records[2])) {
                            std::cerr << "Incomplete VSC DC record\n";
                            moreData = false;
                            moreSections = false;
                            continue;
                        }
                        trimString(records[1]);
                        trimString(records[2]);
                        if (records[1].empty() || records[2].empty() || records[1][0] == '0' ||
                            records[2][0] == '0') {
                            std::cerr << "Incomplete VSC DC record\n";
                            moreData = false;
                            continue;
                        }
                        rawReadVscDc(parentObject,
                                     records,
                                     busList,
                                     ++dcLineSequence,
                                     dcVoltageControlledBuses);
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::INTER_AREA_TRANSFER:
                while (moreData) {
                    if (checkNextLine(file, line)) {
                        const auto fields = splitlineQuotes(line);
                        if (fields.size() < 4) {
                            std::cerr << "Invalid inter-area transfer record: " << line << '\n';
                            continue;
                        }
                        const auto fromAreaID = numeric_conversion<index_t>(fields[0], 0);
                        const auto toAreaID = numeric_conversion<index_t>(fields[1], 0);
                        const auto scheduledMW = numeric_conversion<double>(fields[3], kNullVal);
                        if (scheduledMW == kNullVal) {
                            std::cerr << "Invalid scheduled MW in inter-area transfer: " << line
                                      << '\n';
                            continue;
                        }
                        if (auto* areaRoot = dynamic_cast<GridArea*>(parentObject)) {
                            areaRoot->setInterAreaTransfer(fromAreaID,
                                                           toAreaID,
                                                           removeQuotes(fields[2]),
                                                           scheduledMW);
                        }
                    } else {
                        moreData = false;
                    }
                }
                break;
            case SectionType::UNSUPPORTED: {
                const auto skippedRecords = skipRawSection(file, line, moreSections);
                if (skippedRecords > 0 && section != nullptr) {
                    const auto label = std::string{section->first};
                    const auto existing =
                        std::find_if(ignoredRawSections.begin(),
                                     ignoredRawSections.end(),
                                     [&label](const auto& entry) { return entry.first == label; });
                    if (existing == ignoredRawSections.end()) {
                        ignoredRawSections.emplace_back(label, skippedRecords);
                    } else {
                        existing->second += skippedRecords;
                    }
                }
                break;
            }
            case SectionType::PREPARSED:
                // Area and impedance-correction data were read in the
                // existing preparse pass; consume them here without warning.
                skipRawSection(file, line, moreSections);
                break;
            case SectionType::UNKNOWN:
            default:
                if (isRawSectionHeader(line)) {
                    const auto label = rawSectionLabel(line);
                    const auto skippedRecords = skipRawSection(file, line, moreSections);
                    if (skippedRecords > 0) {
                        const auto existing = std::find_if(ignoredRawSections.begin(),
                                                           ignoredRawSections.end(),
                                                           [&label](const auto& entry) {
                                                               return entry.first == label;
                                                           });
                        if (existing == ignoredRawSections.end()) {
                            ignoredRawSections.emplace_back(label, skippedRecords);
                        } else {
                            existing->second += skippedRecords;
                        }
                    }
                } else {
                    skipRawSection(file, line, moreSections);
                }
                break;
        }
    }

    std::string diagnostics;
    if (!busSectionHeaderFound) {
        diagnostics = fileName +
            ": RAW import did not find the required BEGIN BUS DATA section; "
            "bus records may be missing.";
    } else if (busRecordCount == 0) {
        diagnostics = fileName + ": RAW import found no bus records.";
    }
    std::vector<std::string_view> missingSections;
    const auto appendMissingSection = [&missingSections](bool seen, std::string_view sectionName) {
        if (!seen) {
            missingSections.push_back(sectionName);
        }
    };
    appendMissingSection(loadSectionSeen, "LOAD DATA");
    appendMissingSection(generatorSectionSeen, "GENERATOR DATA");
    appendMissingSection(branchSectionSeen, "BRANCH DATA");
    if (opt.version >= 29) {
        appendMissingSection(transformerSectionSeen, "TRANSFORMER DATA");
    }
    if (!missingSections.empty()) {
        if (diagnostics.empty()) {
            diagnostics = fileName + ": RAW import is missing section marker(s):";
        } else {
            diagnostics += "\nMissing section marker(s):";
        }
        for (const auto sectionName : missingSections) {
            diagnostics += "\n  BEGIN ";
            diagnostics += sectionName;
        }
        diagnostics += "\n  These record types may not have been imported.";
    }
    for (const auto& [sectionName, count] : ignoredRawSections) {
        if (diagnostics.empty()) {
            diagnostics = fileName + ": RAW import diagnostic:";
        }
        diagnostics += "\n  ";
        diagnostics += sectionName;
        diagnostics += " contains ";
        diagnostics += std::to_string(count);
        diagnostics += (count == 1U) ?
            " non-comment data line that the RAW reader does not import." :
            " non-comment data lines that the RAW reader does not import.";
    }
    if (shuntsWithoutVoltageBand > 0) {
        if (diagnostics.empty()) {
            diagnostics = fileName + ": RAW import diagnostic:";
        }
        diagnostics += "\n  Held BINIT for " + std::to_string(shuntsWithoutVoltageBand) +
            " voltage-controlled shunt records with both voltage limits set to zero.";
    }
    if (!diagnostics.empty()) {
        parentObject->log(parentObject, PrintLevel::WARNING, diagnostics);
    }

    file.close();
}

static bool isRawSectionHeader(const std::string& line)
{
    const auto upperLine = convertToUpperCase(line);
    return !line.empty() && (line[0] == '0') && upperLine.contains("BEGIN");
}

static std::string rawSectionLabel(const std::string& line)
{
    const auto upperLine = convertToUpperCase(line);
    const auto beginPosition = upperLine.find("BEGIN");
    if (beginPosition == std::string::npos) {
        return "unrecognized RAW section";
    }
    const auto label = trim(std::string_view{line}.substr(beginPosition));
    return std::string{label};
}

static std::size_t skipRawSection(std::ifstream& file, std::string& line, bool& moreSections)
{
    std::size_t recordCount = 0;
    while (std::getline(file, line)) {
        trimString(line);
        if (line.empty() || line.starts_with("@!")) {
            continue;
        }
        if (line[0] == '0') {
            return recordCount;
        }
        ++recordCount;
    }
    moreSections = false;
    return recordCount;
}

static GridBus* rawDcLookupBus(const std::vector<GridBus*>& busList, int busNumber)
{
    if ((busNumber <= 0) || std::cmp_greater_equal(busNumber, busList.size()) ||
        busList[busNumber] == nullptr) {
        return nullptr;
    }
    return busList[busNumber];
}

static double rawDcField(const stringVector& record, size_t index);

static bool rawDcUseVoltageControl(GridBus* bus,
                                   int busNumber,
                                   std::unordered_set<int>& voltageControlledBuses)
{
    auto* acBus = dynamic_cast<AcBus*>(bus);
    if ((acBus == nullptr) ||
        (acBus->getMode(cPflowSolverMode) != static_cast<int>(GridBus::BusType::PQ))) {
        return false;
    }
    // PowerModels adds a voltage equality for every dcline terminal.  The
    // equations are redundant if several RAW DC records share a PQ bus.  Keep
    // one controller and retain the other terminal's specified q=0 start
    // value, producing a nonsingular GridDyn system with the same voltage.
    return voltageControlledBuses.insert(busNumber).second;
}

static void rawReadTwoTerminalDc(CoreObject* parentObject,
                                 const std::array<std::string, 3>& records,
                                 const std::vector<GridBus*>& busList,
                                 index_t sequence,
                                 double basePower)
{
    const auto header = splitlineQuotes(records[0]);
    const auto rectifier = splitline(records[1]);
    const auto inverter = splitline(records[2]);
    if ((header.size() < 5) || rectifier.empty() || inverter.empty()) {
        std::cerr << "Invalid two-terminal DC record\n";
        return;
    }

    const auto mdc = numeric_conversion<int>(header[1], 0);
    const auto setvl = numeric_conversion<double>(header[3], 0.0);
    const auto vschd = numeric_conversion<double>(header[4], 0.0);

    const auto fromBusNumber = parseRawBusNumber<int>(rectifier[0]).valueOr(0);
    const auto toBusNumber = parseRawBusNumber<int>(inverter[0]).valueOr(0);
    auto* fromBus = rawDcLookupBus(busList, fromBusNumber);
    auto* toBus = rawDcLookupBus(busList, toBusNumber);
    if ((fromBus == nullptr) || (toBus == nullptr)) {
        std::cerr << "Invalid AC bus in two-terminal DC record\n";
        return;
    }

    const auto name = std::string(trim(removeQuotes(header[0])));
    const auto localLcc = [](const stringVector& record) {
        const auto optionalField = [&](size_t index) {
            return index < record.size() ?
                numeric_conversion<double>(trim(removeQuotes(record[index])), 0.0) :
                0.0;
        };
        // Some RAW exports include a converter node number after the angle bus.
        const auto transformer = record.size() >= 18 ? 14U : 13U;
        return record.size() >= 9 && optionalField(12) == 0.0 &&
            optionalField(transformer) == 0.0 && optionalField(transformer + 1) == 0.0 &&
            optionalField(transformer + 3) == 0.0;
    };
    if (mdc < 0 || mdc > 2 || !localLcc(rectifier) || !localLcc(inverter)) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "Skipped RAW two-terminal DC line '" + name + "' (" +
                              std::to_string(fromBusNumber) + " to " + std::to_string(toBusNumber) +
                              ") due to unsupported converter fields or control mode");
        return;
    }

    using Lcc = links::LccDcLine;
    const auto readConverter = [](const stringVector& record) -> Lcc::Converter {
        const auto tap = rawDcField(record, 8);
        return {.bridges = numeric_conversion<int>(record[1], 0),
                .valveBaseKv = rawDcField(record, 6) * rawDcField(record, 7),
                .resistanceOhm = rawDcField(record, 4),
                .reactanceOhm = rawDcField(record, 5),
                .tap = tap,
                .minTap = record.size() > 10 ? rawDcField(record, 10) : tap,
                .maxTap = record.size() > 9 ? rawDcField(record, 9) : tap,
                .tapStep = rawDcField(record, 11),
                .minAngleDeg = rawDcField(record, 3),
                .nominalMaxAngleDeg = rawDcField(record, 2)};
    };
    auto control = Lcc::Control::Blocked;
    if (mdc == 1) {
        control = setvl < 0.0 ? Lcc::Control::InverterPower : Lcc::Control::RectifierPower;
    } else if (mdc == 2) {
        control = Lcc::Control::Current;
    }
    const Lcc::Data data{.converters = {readConverter(rectifier), readConverter(inverter)},
                         .control = control,
                         .resistanceOhm = rawDcField(header, 2),
                         .order = std::abs(setvl) * (mdc == 2 ? 0.001 : 1.0),
                         .scheduledVoltageKv = vschd,
                         .compoundingOhm = rawDcField(header, 6),
                         .currentMargin = rawDcField(header, 7),
                         .switchVoltageKv = rawDcField(header, 5)};
    if (!data.valid()) {
        std::cerr << "RAW LCC '" << name << "' (" << fromBusNumber << " to " << toBusNumber
                  << ") blocked: invalid converter or line data"
                  << " (minimum alpha " << data.converters[0].minAngleDeg << ", minimum gamma "
                  << data.converters[1].minAngleDeg << ")\n";
    }
    auto* link = addLccDcLine(parentObject,
                              fromBus,
                              toBus,
                              parentObject->getName() + "_psse_dc_" + std::to_string(sequence),
                              data,
                              basePower);
    link->setDescription(name);
}

static double rawDcField(const stringVector& record, size_t index)
{
    return (index < record.size()) ? numeric_conversion<double>(record[index], 0.0) : 0.0;
}

static double rawVscTransferLimit(const stringVector& converter)
{
    // PSS/E VSC converter fields: SMAX, IMAX, PWF, MAXQ, MINQ start at 8.
    if (converter.size() < 13) {
        return 0.0;
    }
    const auto smax = rawDcField(converter, 8);
    const auto imax = rawDcField(converter, 9);
    if ((smax == 0.0) && (imax == 0.0)) {
        return std::max(std::abs(rawDcField(converter, 11)), std::abs(rawDcField(converter, 12)));
    }
    return std::min(imax, smax);
}

static void rawReadVscDc(CoreObject* parentObject,
                         const std::array<std::string, 3>& records,
                         const std::vector<GridBus*>& busList,
                         index_t sequence,
                         std::unordered_set<int>& voltageControlledBuses)
{
    const auto header = splitlineQuotes(records[0]);
    const auto fromConverter = splitline(records[1]);
    const auto toConverter = splitline(records[2]);
    if ((header.size() < 3) || (fromConverter.size() < 2) || (toConverter.size() < 2)) {
        std::cerr << "Invalid VSC DC record\n";
        return;
    }

    const auto fromBusNumber = parseRawBusNumber<int>(fromConverter[0]).valueOr(0);
    const auto toBusNumber = parseRawBusNumber<int>(toConverter[0]).valueOr(0);
    auto* fromBus = rawDcLookupBus(busList, fromBusNumber);
    auto* toBus = rawDcLookupBus(busList, toBusNumber);
    if ((fromBus == nullptr) || (toBus == nullptr)) {
        std::cerr << "Invalid AC bus in VSC DC record\n";
        return;
    }

    const auto mdc = numeric_conversion<int>(header[1], 0);
    const auto fromType = numeric_conversion<int>(fromConverter[1], 0);
    const auto toType = numeric_conversion<int>(toConverter[1], 0);
    const auto fromMode = numeric_conversion<int>(fromConverter[2], 0);
    const auto toMode = numeric_conversion<int>(toConverter[2], 0);
    const auto name = std::string(trim(removeQuotes(header[0])));
    const auto resistance = numeric_conversion<double>(header[2], 0.0);
    const auto loss0 = (rawDcField(fromConverter, 5) + rawDcField(toConverter, 5) +
                        rawDcField(fromConverter, 7) + rawDcField(toConverter, 7)) *
        1e-3;
    const auto loss1 = (rawDcField(fromConverter, 6) + rawDcField(toConverter, 6)) * 1e-3;
    const auto rating =
        std::max(rawVscTransferLimit(fromConverter), rawVscTransferLimit(toConverter));
    const auto fromVoltageTarget =
        (rawDcField(fromConverter, 2) == 1.0) ? rawDcField(fromConverter, 4) : 1.0;
    const auto toVoltageTarget =
        (rawDcField(toConverter, 2) == 1.0) ? rawDcField(toConverter, 4) : 1.0;

    // The RAW VSC equivalent starts at zero active transfer, as in PowerModels.
    auto* link =
        new links::RawDcLine(parentObject->getName() + "_psse_dc_" + std::to_string(sequence));
    link->setDescription("PSS/E RAW VSC DC compatibility import; name='" + name +
                         "', MDC=" + std::to_string(mdc) + ", RDC=" + std::to_string(resistance) +
                         ", loss0=" + std::to_string(loss0) + ", loss1=" + std::to_string(loss1) +
                         ", qminf=" + std::to_string(rawDcField(fromConverter, 12)) +
                         ", qmaxf=" + std::to_string(rawDcField(fromConverter, 11)) +
                         ", qmint=" + std::to_string(rawDcField(toConverter, 12)) +
                         ", qmaxt=" + std::to_string(rawDcField(toConverter, 11)));
    link->updateBus(fromBus, 1);
    link->updateBus(toBus, 2);
    auto* linkParent = getReaderLinkParent(parentObject, link);
    try {
        linkParent->add(link);
    }
    catch (const ObjectAddFailure&) {
        addToParentWithRename(link, linkParent);
    }
    link->set("pset", 0.0, MW);
    link->set("lossfraction", loss1);
    link->set("from_vtarget", fromVoltageTarget);
    link->set("to_vtarget", toVoltageTarget);
    link->set("from_voltage_control",
              fromMode == 1 &&
                      rawDcUseVoltageControl(fromBus, fromBusNumber, voltageControlledBuses) ?
                  1.0 :
                  0.0);
    link->set("to_voltage_control",
              toMode == 1 && rawDcUseVoltageControl(toBus, toBusNumber, voltageControlledBuses) ?
                  1.0 :
                  0.0);
    if (rating > 0.0) {
        link->set("rating", rating, MW);
    }
    if (mdc == 0 || fromType == 0 || toType == 0) {
        link->switchMode(1, true);
        link->switchMode(2, true);
    }
}

static int getPSSversion(const std::string& line)
{
    int ver = 29;
    auto slp = line.find_first_of('/');
    if (slp == std::string::npos) {
        return ver;
    }

    auto sloc = line.find("PSS", slp);
    if (sloc != std::string::npos) {
        auto dloc = line.find_first_of('-', sloc + 3);
        auto sploc = line.find_first_of(' ', dloc);
        ver = gmlc::utilities::numConv<int>(
            std::string_view{line}.substr(dloc + 1, sploc - dloc - 2));
    } else {
        sloc = line.find("VER", slp);
        if (sloc != std::string::npos) {
            ver = gmlc::utilities::numConv<int>(std::string_view{line}.substr(sloc + 3, 4));
            return ver;
        }
        sloc = line.find("version", slp);
        if (sloc != std::string::npos) {
            ver = gmlc::utilities::numConv<int>(std::string_view{line}.substr(sloc + 7, 4));
            return ver;
        }
    }
    return ver;
}

static constexpr std::array<std::pair<std::string_view, SectionType>, 28> sectionNames{{
    {"BEGIN FIXED SHUNT", SectionType::FIXED_SHUNT},
    {"BEGIN SWITCHED SHUNT DATA", SectionType::SWITCHED_SHUNT},
    {"BEGIN AREA DATA", SectionType::PREPARSED},
    {"BEGIN AREA INTERCHANGE DATA", SectionType::PREPARSED},
    {"BEGIN TWO-TERMINAL DC LINE DATA", SectionType::TWO_TERMINAL_DC},
    {"BEGIN TWO-TERMINAL DC DATA", SectionType::TWO_TERMINAL_DC},
    {"BEGIN VOLTAGE SOURCE CONVERTER DATA", SectionType::VSC_DC},
    {"BEGIN VSC DC LINE DATA", SectionType::VSC_DC},
    {"BEGIN TRANSFORMER IMPEDANCE CORRECTION DATA", SectionType::UNSUPPORTED},
    {"BEGIN IMPEDANCE CORRECTION TABLE DATA", SectionType::PREPARSED},
    {"BEGIN IMPEDANCE CORRECTION DATA", SectionType::PREPARSED},
    {"BEGIN MULTI-TERMINAL DC LINE DATA", SectionType::UNSUPPORTED},
    {"BEGIN MULTI-TERMINAL DC DATA", SectionType::UNSUPPORTED},
    {"BEGIN MULTI-SECTION LINE GROUP DATA", SectionType::UNSUPPORTED},
    {"BEGIN MULTI-SECTION LINE DATA", SectionType::UNSUPPORTED},
    {"BEGIN ZONE DATA", SectionType::UNSUPPORTED},
    {"BEGIN INTER-AREA TRANSFER DATA", SectionType::INTER_AREA_TRANSFER},
    {"BEGIN OWNER DATA", SectionType::UNSUPPORTED},
    {"BEGIN FACTS CONTROL DEVICE DATA", SectionType::UNSUPPORTED},
    {"BEGIN FACTS DEVICE DATA", SectionType::UNSUPPORTED},
    {"BEGIN LOAD DATA", SectionType::LOAD},
    {"BEGIN GENERATOR DATA", SectionType::GENERATOR},
    {"BEGIN BRANCH DATA", SectionType::BRANCH},
    {"BEGIN TRANSFORMER ADJUSTMENT DATA", SectionType::TXADJ},
    {"BEGIN TRANSFORMER DATA", SectionType::TX},
    {"BEGIN GNE DEVICE DATA", SectionType::UNSUPPORTED},
    {"BEGIN GNE DATA", SectionType::UNSUPPORTED},
    {"BEGIN INDUCTION MACHINE DATA", SectionType::UNSUPPORTED},
}};

static const std::pair<std::string_view, SectionType>* findRawSection(const std::string& line)
{
    const auto upperLine = convertToUpperCase(line);
    for (const auto& sectionName : sectionNames) {
        if (!sectionName.first.empty() && upperLine.contains(sectionName.first)) {
            return &sectionName;
        }
    }
    return nullptr;
}

static int rawReadBus(GridBus* bus, const std::string& line, BasicReaderInfo& opt)
{
    double baseVoltage = 0.0;
    double voltageMagnitude = 0.0;
    double voltageAngle = 0.0;
    int area = 0;
    int type;

    auto strvec = splitlineQuotes(line);
    // get the bus name
    auto temp = trim(strvec[0]);
    auto temp2 = trim(removeQuotes(strvec[1]));

    if (opt.prefix.empty()) {
        if (temp2.empty())  // 12 spaces is default value which would all get trimmed
        {
            temp2 = "BUS_" + temp;
        }
    } else {
        if (temp2.empty())  // 12 spaces is default value which would all get trimmed
        {
            temp2 = opt.prefix + "_BUS_" + temp;
        } else {
            temp2 = opt.prefix + '_' + temp2;
        }
    }
    bus->setName(temp2);

    // get the localBaseVoltage
    baseVoltage = gmlc::utilities::numConv<double>(strvec[2]);
    if (baseVoltage > 0.0) {
        bus->set("basevoltage", baseVoltage);
    }

    // get the bus type
    if (strvec[3].empty()) {
        type = 1;
    } else {
        type = gmlc::utilities::numConv<int>(strvec[3]);
    }

    switch (type) {
        case 1:
            temp = "PQ";
            break;
        case 2:
            temp = "PV";
            break;
        case 3:
            temp = "swing";
            break;
        case 4:
            bus->disable();
            temp = "PQ";
            break;
        default:
            bus->disable();
    }
    bus->set("type", temp);
    if (opt.version >= 31) {
        area = numeric_conversion<int>(strvec[4], 0);
        const auto zone = numeric_conversion<double>(strvec[5], 1.0);
        bus->set("zone", zone);
        // skip the owner information
        // get the voltage and angle specifications
        voltageMagnitude = numeric_conversion<double>(strvec[7], 0.0);
        voltageAngle = numeric_conversion<double>(strvec[8], 0.0);
        if (strvec.size() > 10) {
            baseVoltage = numeric_conversion<double>(strvec[9], 0.0);
            if (baseVoltage != 0.0) {
                bus->set("vmax", baseVoltage);
            }
            baseVoltage = numeric_conversion<double>(strvec[10], 0.0);
            if (baseVoltage != 0.0) {
                bus->set("vmin", baseVoltage);
            }
        }
    } else {
        area = numeric_conversion<int>(strvec[6], 0);
        // get the zone information
        const auto zone = numeric_conversion<double>(strvec[7], 0.0);
        bus->set("zone", zone);

        // RAW v29/v30 retain the fixed bus shunt fields, so VM and VA are
        // shifted two columns relative to v31 and later.  Loading ZONE as VM
        // produced initial voltages as high as 9 pu and made otherwise valid
        // v30 cases appear to fail in the nonlinear solver.
        voltageMagnitude = numeric_conversion<double>(strvec[8], 0.0);
        voltageAngle = numeric_conversion<double>(strvec[9], 0.0);
        // load the fixed shunt data
        const auto realAdmittance = numeric_conversion<double>(strvec[4], 0.0);
        const auto reactiveAdmittance = numeric_conversion<double>(strvec[5], 0.0);
        if ((realAdmittance != 0) || (reactiveAdmittance != 0)) {
            auto* fixedLoad = gLdfactory->makeTypeObject();
            bus->add(fixedLoad);
            if (realAdmittance != 0.0) {
                fixedLoad->set("yp", realAdmittance, MW);
            }
            if (reactiveAdmittance != 0.0) {
                fixedLoad->set("yq", -reactiveAdmittance, MVAR);
            }
        }
    }

    if (voltageAngle != 0) {
        bus->set("angle", voltageAngle, deg);
    }
    if (voltageMagnitude != 0) {
        // Preserve the solved RAW bus voltage as the local control target.
        // This mirrors the EPC reader and prevents a remote generator's VS
        // value from overwriting the terminal voltage while generators are
        // read sequentially.
        bus->set("vtarget", voltageMagnitude);
        bus->set("voltage", voltageMagnitude);
    }

    return area;
}

static void rawReadLoad(GridLoad* loadObject, const std::string& line, BasicReaderInfo& /*bri*/)
{
    // version 32:
    //  0,  1,      2,    3,    4,    5,    6,      7,   8,  9, 10,   11
    // Bus, Id, Status, Area, Zone, PL(MW), QL (MW), IP, IQ, YP, YQ, OWNER

    auto strvec = splitline(line);

    // get the load index and name
    auto temp = trim(removeQuotes(strvec[1]));

    auto prefix = loadObject->getParent()->getName() + "_load_" + temp;
    loadObject->setName(prefix);

    // get the status
    auto status = gmlc::utilities::numConv<int>(strvec[2]);
    if (status == 0) {
        loadObject->disable();
    }
    // skip the area and zone information for now

    // get the constant power part of the load
    auto realPower = numeric_conversion<double>(strvec[5], 0.0);
    auto reactivePower = numeric_conversion<double>(strvec[6], 0.0);
    if (realPower != 0.0) {
        loadObject->set("p", realPower, MW);
    }
    if (reactivePower != 0.0) {
        loadObject->set("q", reactivePower, MVAR);
    }
    // get the constant current part of the load
    realPower = numeric_conversion<double>(strvec[7], 0.0);
    reactivePower = numeric_conversion<double>(strvec[8], 0.0);
    if (realPower != 0.0) {
        loadObject->set("ip", realPower, MW);
    }
    if (reactivePower != 0.0) {
        loadObject->set("iq", reactivePower, MVAR);
    }
    // get the impedance part of the load
    realPower = numeric_conversion<double>(strvec[9], 0.0);
    reactivePower = numeric_conversion<double>(strvec[10], 0.0);
    if (realPower != 0.0) {
        loadObject->set("yp", realPower, MW);
    }
    if (reactivePower != 0.0) {
        loadObject->set("yq", -reactivePower, MVAR);
    }
    // ignore the owner field
}

static void
    rawReadFixedShunt(GridLoad* loadObject, const std::string& line, BasicReaderInfo& /*bri*/)
{
    // 0,    1,      2,      3,      4
    // Bus, name, Status, g (MW), b (Mvar)
    auto strvec = splitline(line);

    // get the load index and name
    auto temp = trim(removeQuotes(strvec[1]));
    auto name = loadObject->getParent()->getName() + "_shunt_" + temp;
    loadObject->setName(name);
    loadObject->setFixedShunt();

    // get the status
    auto status = gmlc::utilities::numConv<int>(strvec[2]);
    if (status == 0) {
        loadObject->disable();
    }
    // skip the area and zone information for now

    // get the constant power part of the load
    const auto conductance = numeric_conversion<double>(strvec[3], 0.0);
    const auto susceptance = numeric_conversion<double>(strvec[4], 0.0);
    if (conductance != 0.0) {
        loadObject->set("yp", conductance, MW);
    }
    if (susceptance != 0.0) {
        loadObject->set("yq", -susceptance, MVAR);
    }
}

static void rawReadGen(Generator* gen,
                       const std::string& line,
                       BasicReaderInfo& opt,
                       std::unordered_map<int, Generator*>& remoteControllers,
                       std::unordered_map<int, std::vector<Generator*>>& remoteControllerGroups,
                       std::unordered_map<int, double>& localVoltageTargets)
{
    // PSS/E v35 adds NREG after IREG.  All generator fields from MBASE
    // onward consequently move one column to the right.
    // v33: I,ID,PG,QG,QT,QB,VS,IREG,MBASE,ZR,ZX,RT,XT,GTAP,STAT,RMPCT,PT,PB
    // v35: I,ID,PG,QG,QT,QB,VS,IREG,NREG,MBASE,ZR,ZX,RT,XT,GTAP,STAT,RMPCT,PT,PB
    auto strvec = splitline(line);
    const size_t generatorFieldOffset = (opt.version >= 35) ? 1U : 0U;

    // get the load index and name
    auto temp = trim(removeQuotes(strvec[1]));

    auto prefix = gen->getParent()->getName() + "_Gen_" + temp;
    gen->setName(prefix);
    // get the status
    auto status = gmlc::utilities::numConv<int>(strvec[14 + generatorFieldOffset]);
    if (status == 0) {
        gen->disable();
    }

    auto machineBase = numeric_conversion<double>(strvec[8 + generatorFieldOffset], 0.0);
    gen->set("mbase", machineBase);

    // Blank QT and QB use the RAW defaults. Equal limits explicitly
    // specify fixed reactive output, including when both are zero.
    const auto qmax = numeric_conversion<double>(strvec[4], 9999.0);
    const auto qmin = numeric_conversion<double>(strvec[5], -9999.0);
    const bool fixedReactivePower = qmax == qmin;
    const auto realPower = numeric_conversion<double>(strvec[2], 0.0);
    const auto scheduledReactivePower =
        numeric_conversion<double>(strvec[3], fixedReactivePower ? qmin : 0.0);
    const auto reactivePower = fixedReactivePower ? qmin : scheduledReactivePower;
    if (realPower != 0.0) {
        gen->set("p", realPower, MW);
    }
    if (reactivePower != 0.0) {
        gen->set("q", reactivePower, MVAR);
    }
    gen->set("qmax", qmax, MVAR);
    gen->set("qmin", qmin, MVAR);
    if (fixedReactivePower) {
        if (gen->isEnabled() && std::abs(scheduledReactivePower - reactivePower) > 1e-6) {
            logging::warning(gen,
                             "RAW generator QG of {} MVAr conflicts with fixed QT and QB of {} "
                             "MVAr; using the specified fixed output",
                             scheduledReactivePower,
                             reactivePower);
        }
        gen->setFlag("local_voltage_control", false);
        gen->setFlag("remote_voltage_control", false);
        gen->setFlag("adjustable_q", false);
    }
    // PT and PB are the generator's real-power capability limits.  EPC
    // imports the corresponding fields; leaving them at +/-infinity in RAW
    // gives slack and recovery adjustments an unbounded participation range.
    const auto pmax = numeric_conversion<double>(strvec[16 + generatorFieldOffset], 0.0);
    auto pmin = numeric_conversion<double>(strvec[17 + generatorFieldOffset], 0.0);
    if ((realPower < 0.0) && (pmin == 0.0)) {
        const auto message = "RAW generator on bus " +
            std::to_string(gen->getParent()->getUserID()) + " (ID " + temp +
            ") has negative real-power dispatch " + std::to_string(realPower) +
            " MW with PB = 0 MW; treating PB as no minimum generation limit";
        gen->log(gen, PrintLevel::WARNING, message);
        pmin = -kBigNum;
    }
    gen->set("pmax", pmax, MW);
    gen->set("pmin", pmin, MW);

    // MBASE is the generator's MVA base.  A large mismatch with the RAW
    // operating point usually indicates source data that deserves review,
    // while still being legal enough to import.  Use apparent power and a
    // deliberately high threshold to avoid warning on ordinary dispatch
    // above the machine base.
    constexpr double mbaseWarningRatio = 4.0;
    const auto apparentPower = std::hypot(realPower, reactivePower);
    if (gen->isEnabled() && (machineBase > 0.0) &&
        (apparentPower > mbaseWarningRatio * machineBase)) {
        const auto ratio = apparentPower / machineBase;
        const auto message = "RAW generator on bus " +
            std::to_string(gen->getParent()->getUserID()) + " (ID " + temp +
            ") has apparent output " + std::to_string(apparentPower) + " MVA versus MBASE " +
            std::to_string(machineBase) + " MVA (" + std::to_string(ratio) +
            "x); verify the RAW MBASE value";
        gen->log(gen, PrintLevel::WARNING, message);
    }

    const auto rbus = numeric_conversion<int>(strvec[7], 0);
    const auto voltageTarget = numeric_conversion<double>(strvec[6], 1.0);
    const bool regulatesVoltage = gen->isEnabled() && !fixedReactivePower;
    if (rbus == 0 && regulatesVoltage && opt.checkFlag(USE_GENERATOR_VOLTAGE_TARGETS) &&
        !opt.checkFlag(USE_BUS_VOLTAGE_TARGETS)) {
        auto* terminalBus = dynamic_cast<GridBus*>(gen->getParent());
        if (terminalBus != nullptr && terminalBus->isEnabled() &&
            (terminalBus->getType() == GridBus::BusType::PV ||
             terminalBus->getType() == GridBus::BusType::SLK)) {
            if (!std::isfinite(voltageTarget) || voltageTarget <= 0.0) {
                throw std::runtime_error("invalid local generator VS on bus " +
                                         std::to_string(terminalBus->getUserID()));
            }
            const auto [existing, inserted] =
                localVoltageTargets.try_emplace(static_cast<int>(terminalBus->getUserID()),
                                                voltageTarget);
            if (!inserted && std::abs(existing->second - voltageTarget) > 1e-6) {
                throw std::runtime_error("inconsistent local generator VS targets on bus " +
                                         std::to_string(terminalBus->getUserID()));
            }
            // Keep VM as the initial voltage; only the control target changes.
            terminalBus->set("vtarget", voltageTarget);
        }
    }
    GridBus* remoteControlBus = nullptr;
    const auto remoteParticipation =
        numeric_conversion<double>(strvec[15 + generatorFieldOffset], 100.0);
    if (rbus != 0 && regulatesVoltage) {
        if (rbus < 0) {
            const auto message = "unsupported negative IREG " + std::to_string(rbus) +
                " for generator on bus " + std::to_string(gen->getParent()->getUserID());
            gen->log(gen, PrintLevel::ERROR, message);
            throw std::runtime_error(message);
        }
        if (!std::isfinite(voltageTarget) || voltageTarget <= 0.0) {
            const auto message = "invalid VS " + std::to_string(voltageTarget) +
                " for remote-regulating generator on bus " +
                std::to_string(gen->getParent()->getUserID());
            gen->log(gen, PrintLevel::ERROR, message);
            throw std::runtime_error(message);
        }
        if (!std::isfinite(remoteParticipation) || remoteParticipation <= 0.0 ||
            remoteParticipation > 100.0) {
            const auto message = "invalid RMPCT " + std::to_string(remoteParticipation) +
                " for generator on bus " + std::to_string(gen->getParent()->getUserID()) +
                " regulating bus " + std::to_string(rbus);
            gen->log(gen, PrintLevel::ERROR, message);
            throw std::runtime_error(message);
        }

        if (const auto existing = remoteControllers.find(rbus);
            existing != remoteControllers.end()) {
            constexpr double remoteVoltageTargetTolerance = 1.0e-6;
            const auto existingTarget = existing->second->get("vtarget");
            if (std::abs(existingTarget - voltageTarget) > remoteVoltageTargetTolerance) {
                const auto message = "inconsistent VS targets in PSS/E RMPCT group on remote bus " +
                    std::to_string(rbus) + ": generators on buses " +
                    std::to_string(existing->second->getParent()->getUserID()) + " and " +
                    std::to_string(gen->getParent()->getUserID()) + " specify " +
                    std::to_string(existingTarget) + " and " + std::to_string(voltageTarget);
                gen->log(gen, PrintLevel::ERROR, message);
                throw std::runtime_error(message);
            }
        }

        remoteControlBus =
            dynamic_cast<GridBus*>(gen->getRoot()->findByUserID("bus", static_cast<index_t>(rbus)));
        if (remoteControlBus == nullptr) {
            const auto message = "IREG remote bus " + std::to_string(rbus) +
                " was not found for generator on bus " +
                std::to_string(gen->getParent()->getUserID());
            gen->log(gen, PrintLevel::ERROR, message);
            throw std::runtime_error(message);
        }

        // Keep the generator's remote target separate from its terminal
        // voltage and preserve its RAW QG as the group sharing bias.
        gen->set("vtarget", voltageTarget);
        gen->set("qbias", reactivePower, MVAR);
        gen->set("vcontrolfrac", remoteParticipation / 100.0);
        remoteControlBus->set("vtarget", voltageTarget);
        gen->add(remoteControlBus);
        remoteControllers.try_emplace(rbus, gen);
        remoteControllerGroups[rbus].push_back(gen);
    }

    auto resistance = numeric_conversion<double>(strvec[9 + generatorFieldOffset], 0.0);
    gen->set("rs", resistance);

    auto reactance = numeric_conversion<double>(strvec[10 + generatorFieldOffset], 0.0);
    gen->set("xs", reactance);

    if (!opt.checkFlag(IGNORE_STEP_UP_TRANSFORMER)) {
        resistance = numeric_conversion<double>(strvec[11 + generatorFieldOffset], 0.0);
        reactance = numeric_conversion<double>(strvec[12 + generatorFieldOffset], 0.0);
        if ((resistance != 0) || (reactance != 0))  // need to add a step up transformer
        {
            auto* oBus = dynamic_cast<GridBus*>(gen->getParent());
            if (oBus == nullptr) {
                throw(ObjectAddFailure(gen));
            }
            GridBus* nBus = gBusfactory->makeTypeObject();
            // The generated generator-side bus has no independent RAW bus card.
            // Inherit the terminal bus base voltage instead of retaining the
            // GridBus default (120 kV), which otherwise makes the imported
            // internal bus metadata inconsistent with the surrounding network.
            nBus->set("basevoltage", oBus->get("basevoltage"));
            auto* lnk = new AcLine(resistance * opt.base / machineBase,
                                   reactance * opt.base /
                                       machineBase);  // we need to adjust to the simulation base as
                                                      // opposed to the machine base

            if (gen->getName().starts_with(oBus->getName())) {
                lnk->setName(gen->getName() + "_TX");
                nBus->setName(gen->getName() + "_TXBUS");
            } else {
                lnk->setName(oBus->getName() + '_' + gen->getName() + "_TX");
                nBus->setName(oBus->getName() + '_' + gen->getName() + "_TXBUS");
            }

            // Keep the generator alive while it is moved from the terminal bus to the
            // newly-created internal bus.  The original bus owns the generator at this
            // point, so removing it before adding the replacement owner can otherwise
            // delete the object and leave a dangling pointer.
            const CoreOwningPtr<Generator> genTransferGuard(gen);
            oBus->remove(gen);
            nBus->add(gen);

            lnk->updateBus(oBus, 1);
            lnk->updateBus(nBus, 2);

            if (!gen->isEnabled()) {
                nBus->disable();
            }
            if (!oBus->isEnabled()) {
                nBus->disable();
            }
            oBus->getParent()->add(nBus);
            getReaderLinkParent(oBus->getParent(), lnk)->add(lnk);
            // get the tap ratio
            const auto tapRatio =
                numeric_conversion<double>(strvec[13 + generatorFieldOffset], 0.0);
            lnk->set("tap", tapRatio);
            // match the voltage and angle of the other bus
            nBus->setVoltageAngle(oBus->getVoltage() * tapRatio, oBus->getAngle());
            // A regulating generator controls its original terminal or IREG
            // across the transformer. A fixed-Q unit has no voltage target.
            if (!fixedReactivePower) {
                gen->add(oBus);
                if (remoteControlBus != nullptr) {
                    gen->add(remoteControlBus);
                }
            }
            // now adjust the newBus angle and Voltage to match the power flows
            lnk->fixPower(-realPower, -reactivePower, 1, 1, MVAR);
            if (!gen->isEnabled()) {
                nBus->disable();
            }
        }
    }
}

static auto generateBranchName(const stringVector& strvec,
                               const std::vector<GridBus*>& busList,
                               const std::string& prefix,
                               int cctIndex = -1)
{
    if (strvec.size() < 2 || (cctIndex >= 0 && std::cmp_greater_equal(cctIndex, strvec.size()))) {
        throw InvalidParameterValue("RAW link record is missing a bus number or circuit ID");
    }
    const auto from = parseRawBusNumber<int>(strvec[0]);
    const auto to = parseRawBusNumber<int>(strvec[1]);
    if (!from || !to || to.value == std::numeric_limits<int>::min()) {
        throw InvalidParameterValue("invalid bus numbers in RAW link: " + strvec[0] + ", " +
                                    strvec[1]);
    }

    const int ind1 = from.value;
    // A negative second bus number encodes the PSS/E metering direction.
    const int ind2 = std::abs(to.value);
    if (ind1 <= 0 || ind2 == 0 || std::cmp_greater_equal(ind1, busList.size()) ||
        std::cmp_greater_equal(ind2, busList.size()) || busList[ind1] == nullptr ||
        busList[ind2] == nullptr) {
        throw InvalidParameterValue("missing bus for RAW link: " + strvec[0] + ", " + strvec[1]);
    }
    // create the bus name
    std::string name;
    if (prefix.empty()) {
        name = busList[ind1]->getName() + "_to_" + busList[ind2]->getName();
    } else if (prefix.back() == '_') {
        name = prefix + busList[ind1]->getName() + "_to_" + busList[ind2]->getName();
    } else {
        name = prefix + '_' + busList[ind1]->getName() + "_to_" + busList[ind2]->getName();
    }
    if (cctIndex >= 0) {
        auto temp = removeQuotes(strvec[cctIndex]);
        trimString(temp);
        if (temp != "1") {
            name.push_back('_');
            name += temp;
        }
    }

    return std::make_tuple(name, ind1, ind2);
}

static void rawReadBranch(CoreObject* parentObject,
                          const std::string& line,
                          std::vector<GridBus*>& busList,
                          BasicReaderInfo& opt)
{
    //
    // I,J,CKT,R,X,B,RATEA,RATEB,RATEC,GI,BI,GJ,BJ,ST,LEN,O1,F1,...,O4,F4
    //
    auto strvec = splitline(line);

    std::string name;
    int ind1;
    int ind2;
    std::tie(name, ind1, ind2) = generateBranchName(strvec, busList, opt.prefix, 2);

    AcLine* lnk = gLinkfactory->makeDirectObject(name);
    // set the base power to that used this model
    lnk->set("basepower", opt.base);

    lnk->updateBus(busList[ind1], 1);
    lnk->updateBus(busList[ind2], 2);

    // check for circuit identifier

    auto* linkParent = getReaderLinkParent(parentObject, lnk);
    try {
        linkParent->add(lnk);
    }
    catch (const ObjectAddFailure&) {
        // must be a parallel branch
        const std::string sub = lnk->getName();
        char parallel = 'a';
        while (lnk->isRoot()) {
            lnk->setName(sub + '_' + parallel);
            parallel = parallel + 1;
            try {
                linkParent->add(lnk);
            }
            catch (const ObjectAddFailure&) {
                if (parallel > 'z') {
                    throw;
                }
            }
        }
    }

    auto resistance = numeric_conversion<double>(strvec[3], 0.0);
    auto reactance = numeric_conversion<double>(strvec[4], 0.0);
    // get line impedances and resistance
    lnk->set("r", resistance);
    lnk->set("x", reactance);
    // get line capacitance
    auto val = numeric_conversion<double>(strvec[5], 0.0);
    lnk->set("b", val);
    // RAW branch records can add independent terminal shunts to the symmetric
    // line charging value.  v26 also stores fixed transformers in this
    // section, using GI/BI for the winding tap ratio and phase angle.  A
    // transformer does not have a separate record unless it has adjustable
    // controls, so identify the v26 tap-ratio range here.  Ordinary branch
    // conductances remain supported, including values such as 0.003.
    const size_t terminalShuntStart = (opt.version >= 35) ? 19U : 9U;
    const auto terminalField1 = numeric_conversion<double>(strvec[terminalShuntStart], 0.0);
    const auto terminalField2 = numeric_conversion<double>(strvec[terminalShuntStart + 1], 0.0);
    const auto terminalField3 = numeric_conversion<double>(strvec[terminalShuntStart + 2], 0.0);
    const auto terminalField4 = numeric_conversion<double>(strvec[terminalShuntStart + 3], 0.0);
    const bool v26Transformer = opt.version <= 26 && terminalField1 >= 0.5 &&
        terminalField1 <= 2.0 && terminalField3 == 0.0 && terminalField4 == 0.0;
    if (!v26Transformer) {
        lnk->set("g1", terminalField1);
        lnk->set("b1", (0.5 * val) + terminalField2);
        lnk->set("g2", terminalField3);
        lnk->set("b2", (0.5 * val) + terminalField4);
    }
    // RAW v35 inserts a branch name before RATE1 through RATE12.
    const size_t ratingStart = (opt.version >= 35) ? 7U : 6U;
    auto ratA = numeric_conversion<double>(strvec[ratingStart], 0.0);
    auto ratB = numeric_conversion<double>(strvec[ratingStart + 1], 0.0);
    auto ratC = numeric_conversion<double>(strvec[ratingStart + 2], 0.0);

    if (ratA != 0.0) {
        lnk->set("ratinga", ratA, MW);
    }
    if (ratB != 0.0 && ratB != ratA) {
        lnk->set("ratingb", ratB, MW);
    }
    if (ratC != 0.0 && ratC != ratA && ratC != ratB) {
        lnk->set("ratingc", ratC, MW);
    }
    int status;
    if (opt.version >= 35) {
        // v35 retains RATE1 through RATE12 before the terminal shunts and
        // STAT. The older layout has only RATEA/B/C, with STAT at column 13.
        status = gmlc::utilities::numConv<int>(strvec[23]);
        if (status == 0) {
            lnk->disable();
        }
    } else if (opt.version >= 29) {
        status = gmlc::utilities::numConv<int>(strvec[13]);
        if (status == 0) {
            lnk->disable();
        }
    } else {
        status = gmlc::utilities::numConv<int>(strvec[15]);
        if (status == 0) {
            lnk->disable();
        }
    }
    if (opt.version <= 26)  // transformers described in this section and in TX adj section
    {
        val = numeric_conversion<double>(strvec[9], 0.0);
        if (val != 0.0) {
            lnk->set("tap", val);
            val = numeric_conversion<double>(strvec[10], 0.0);
            if (val != 0) {
                lnk->set("tapangle", val, deg);
            }
        }
    }

    // skip the load flow area and loss zone and circuit for now

    // get the branch impedance

    // TODO(phlpt): Get the other parameters; not critical for power flow.
}

static void rawReadTXadj(CoreObject* parentObject,
                         const std::string& line,
                         std::vector<GridBus*>& busList,
                         BasicReaderInfo& opt)
{
    // int status;

    auto strvec = splitline(line);

    std::string name;
    int ind1;
    int ind2;
    // RAW v26 stores transformers as ordinary branch records and places their
    // tap-control data in the separate transformer-adjustment section.  The
    // first three fields are I, J, and circuit, so resolve the same name that
    // rawReadBranch() created rather than looking for the v33+ "tx_" namespace.
    // Keep the legacy lookup isolated to the v26 path; newer transformer
    // records are named and constructed by rawReadTxV33/rawReadTX directly.
    if (opt.version <= 26) {
        std::tie(name, ind1, ind2) = generateBranchName(strvec, busList, opt.prefix, 2);
    } else {
        std::tie(name, ind1, ind2) =
            generateBranchName(strvec, busList, (opt.prefix.empty()) ? "tx_" : opt.prefix + "_tx_");
    }

    auto* lnk = static_cast<AcLine*>(parentObject->find(name));

    if (lnk == nullptr) {
        parentObject->log(parentObject, PrintLevel::ERROR, "unable to locate link " + name);
        return;
    }

    auto* adjTX = new links::AdjustableTransformer();
    lnk->clone(adjTX);
    lnk->addOwningReference();
    auto* linkParent = lnk->getParent();
    if (linkParent == nullptr) {
        throw(ObjectRemoveFailure(lnk));
    }
    linkParent->remove(lnk);
    adjTX->updateBus(lnk->getBus(1), 1);
    adjTX->updateBus(lnk->getBus(2), 2);
    lnk->updateBus(nullptr, 1);
    lnk->updateBus(nullptr, 2);
    removeReference(lnk);
    if (opt.version <= 26) {
        // TXADJ independently identifies this branch as a transformer. Clear
        // the terminal shunts defensively on the clone in case a producer
        // used a tap value outside the normal v26 range used above.
        adjTX->set("g1", 0.0);
        adjTX->set("b1", 0.0);
        adjTX->set("g2", 0.0);
        adjTX->set("b2", 0.0);
    }
    getReaderLinkParent(parentObject, adjTX)->add(adjTX);
    const auto initialTapAngle = adjTX->getTapAngle();
    int code;
    if (initialTapAngle != 0) {
        adjTX->set("mode", "mw");
        adjTX->set("stepmode", "continuous");
        code = 3;
    } else {
        adjTX->set("mode", "voltage");
        code = 1;
    }
    // get the control bus
    if (code != 3) {
        auto cind = numeric_conversion<int>(strvec[3], 0);
        if (cind > 0) {
            if (cind == ind1) {
                adjTX->setControlBus(1);
            } else if (cind == ind2) {
                adjTX->setControlBus(2);
            } else {
                adjTX->setControlBus(
                    static_cast<GridBus*>(adjTX->getParent()->findByUserID("bus", cind)));
            }
        } else {
            if (-cind == ind1) {
                adjTX->setControlBus(1);
            } else if (-cind == ind2) {
                adjTX->setControlBus(2);
            } else {
                adjTX->setControlBus(
                    static_cast<GridBus*>(adjTX->getParent()->findByUserID("bus", -cind)));
                adjTX->set("direction", -1);
            }
        }
    }
    //
    auto maxTap = numeric_conversion<double>(strvec[4], 0.0);
    auto minTap = numeric_conversion<double>(strvec[5], 0.0);
    if ((maxTap - minTap > 1.0) && (code != 3)) {
        adjTX->set("mode", "mw");
        adjTX->set("stepmode", "continuous");
        code = 3;
    }
    if (code == 3) {
        // Preserve a PSS/E initial phase angle that is just outside the
        // declared limits.  Use radians throughout this comparison so the
        // value copied from the branch is not converted to degrees and back
        // before the AdjustableTransformer limit setters see it.
        const auto maxTapAngle = (std::max)(initialTapAngle, maxTap * kPI / 180.0);
        const auto minTapAngle = (std::min)(initialTapAngle, minTap * kPI / 180.0);
        adjTX->set("maxtapangle", maxTapAngle, rad);
        adjTX->set("mintapangle", minTapAngle, rad);
    } else {
        if (maxTap < minTap) {
            std::swap(maxTap, minTap);
        }
        adjTX->set("maxtap", maxTap);
        adjTX->set("mintap", minTap);
    }
    maxTap = numeric_conversion<double>(strvec[6], 0.0);
    minTap = numeric_conversion<double>(strvec[7], 0.0);
    if ((maxTap - minTap > 1.0) && (code == 1)) {
        adjTX->set("mode", "mvar");
        code = 2;
    }
    if (code == 1) {
        if (maxTap - minTap > 0.00001) {
            adjTX->set("vmax", maxTap);
            adjTX->set("vmin", minTap);
        }
    } else if (code == 3) {
        if (maxTap - minTap > 0.00001) {
            adjTX->set("pmax", maxTap, MW);
            adjTX->set("pmin", minTap, MW);
        }
    } else {
        if (maxTap - minTap > 0.00001) {
            adjTX->set("qmax", maxTap, MVAR);
            adjTX->set("qmin", minTap, MVAR);
        }
    }
    if (code != 3)  // get the stepsize
    {
        auto val = numeric_conversion<double>(strvec[8], 0.0);
        if (val != 0) {
            // abs required since for some reason the file can have negative step sizes
            // I think just to do reverse indexing which I don't do.
            adjTX->set("stepsize", std::abs(val));
        } else {
            adjTX->set("stepmode", "continuous");
        }
    }
    auto cind = numeric_conversion<int>(strvec[9], 0);
    if (cind != 0) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "transformer impedance tables not implemented yet ");
    }
    cind = numeric_conversion<int>(strvec[10], 0);
    {
        if (cind == 0) {
            adjTX->set("no_pflow_adjustments", 1);
        }
    }
    maxTap = numeric_conversion<double>(strvec[11], 0.0);
    minTap = numeric_conversion<double>(strvec[12], 0.0);
    if ((maxTap != 0) || (minTap != 0)) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "load drop compensation not implemented yet ");
    }
}

static int rawReadTxV33(CoreObject* parentObject,
                        stringVec& txlines,
                        std::vector<GridBus*>& busList,
                        BasicReaderInfo& opt,
                        const ImpedanceCorrectionTables& correctionTables)
{
    /* version 33
    # """
    # I,J,K,CKT,CW,CZ,CM,MAG1,MAG2,NMETR,'NAME',STAT,O1,F1,...,O4,F4
    # R1-2,X1-2,SBASE1-2
    # WINDV1,NOMV1,ANG1,RATA1,RATB1,RATC1,COD1,CONT1,RMA1,RMI1,VMA1,VMI1,NTP1,TAB1,CR1,CX1
    # WINDV2,NOMV2
    #
    # """

    110, 70401,     0,'1 ',1,2,1, 0.00000E+00, 0.00000E+00,2,'            ',1,   1,1.0000, 0,1.0000,
    0,1.0000,   0,1.0000,'            ' 0.00000E+0, 8.00000E-2,   100.00 1.00000,   0.000,   0.000,
    0.00,     0.00,     0.00, 0,      0, 1.10000, 0.90000, 1.10000, 0.90000,  33, 0, 0.00000,
    0.00000,  0.000 1.00000,   0.000

    */
    // GridBus *bus3;
    AcLine* lnk = nullptr;

    stringVec strvec5;
    auto strvec = splitline(txlines[0]);

    auto strvec2 = splitline(txlines[1]);
    auto strvec3 = splitline(txlines[2]);
    auto strvec4 = splitline(txlines[3]);
    // v35 expands RATA/B/C to RATE1 through RATE12, then adds NOD after
    // CONT. Fields through RATC are unchanged; control fields move by 9
    // and the tap-limit/table fields after NOD move by 10.
    const size_t windingControlOffset = (opt.version >= 35) ? 9U : 0U;
    const size_t windingTailOffset = (opt.version >= 35) ? 10U : 0U;

    std::string name;
    int ind1;
    int ind2;
    std::tie(name, ind1, ind2) =
        generateBranchName(strvec, busList, (opt.prefix.empty()) ? "tx_" : opt.prefix + "_tx_", 3);

    const int ind3 = gmlc::utilities::numConv<int>(strvec[2]);
    int tline = 4;
    if (ind3 != 0) {
        tline = 5;
        strvec5 = splitline(txlines[4]);
        rawReadThreeWindingTransformer(parentObject,
                                       strvec,
                                       strvec2,
                                       {strvec3, strvec4, strvec5},
                                       busList,
                                       opt,
                                       correctionTables);
        return tline;
    }

    auto* bus1 = busList[ind1];
    auto* bus2 = busList[ind2];
    const int code = gmlc::utilities::numConv<int>(strvec3[6 + windingControlOffset]);
    const int controlCode = std::abs(code);
    // In RAW v35, a negative winding-control code specifies a fixed/manual
    // control. Do not construct an AdjustableTransformer for those records:
    // its adjustment state is inappropriate for a fixed phase shifter.
    const bool fixedV35Control = (opt.version >= 35 && code < 0);
    if (fixedV35Control) {
        lnk = gLinkfactory->makeDirectObject(name);
    } else {
        switch (controlCode) {
            case 0:
            default:
                lnk = gLinkfactory->makeDirectObject(name);
                break;
            case 1:
                if (opt.prefix.empty()) {
                    name.insert(0, "vadj");
                }
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "voltage");
                break;
            case 2:
                if (opt.prefix.empty()) {
                    name.insert(0, "qadj");
                }
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "mvar");
                break;
            case 3:
                if (opt.prefix.empty()) {
                    name.insert(0, "padj");
                }
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "mw");
                break;
        }
    }
    auto* adjTX = dynamic_cast<links::AdjustableTransformer*>(lnk);
    if (code < 0 && !fixedV35Control && adjTX != nullptr)  // account for older negative code values
    {
        adjTX->set("mode", "manual");
    }
    lnk->set("basepower", opt.base);
    lnk->updateBus(bus1, 1);
    lnk->updateBus(bus2, 2);

    auto* linkParent = getReaderLinkParent(parentObject, lnk);
    try {
        linkParent->add(lnk);
    }
    catch (const ObjectAddFailure&) {
        // must be a parallel branch
        const auto& sub = lnk->getName();
        char suffix = 'a';
        while (lnk->isRoot()) {
            lnk->setName(sub + '_' + suffix);
            suffix = suffix + 1;
            try {
                linkParent->add(lnk);
            }
            catch (const ObjectAddFailure&) {
                if (suffix > 'z') {
                    throw;
                }
            }
        }
    }

    // skip the load flow area and loss zone and circuit for now

    // get the branch impedance

    const auto impedanceType = numeric_conversion<int>(strvec[5], 1);

    auto resistance = numeric_conversion<double>(strvec2[0], 0.0);
    auto reactance = numeric_conversion<double>(strvec2[1], 0.0);
    const auto impedanceCorrection =
        correctionFactor(correctionTables,
                         numeric_conversion<int>(strvec3[13 + windingTailOffset], 0),
                         numeric_conversion<double>(strvec3[2], 0.0));
    resistance *= impedanceCorrection;
    reactance *= impedanceCorrection;

    auto vn1 = numeric_conversion<double>(strvec3[1], 0.0);
    auto vn2 = numeric_conversion<double>(strvec4[1], 0.0);

    auto bv1 = bus1->get("basevoltage");
    auto bv2 = bus2->get("basevoltage");

    const auto magnetizingAdmittance =
        rawMagnetizingAdmittance(parentObject,
                                 numeric_conversion<int>(strvec[6], 1),
                                 numeric_conversion<double>(strvec[7], 0.0),
                                 numeric_conversion<double>(strvec[8], 0.0),
                                 opt.base);
    // PSS/E MAG1/MAG2 belong to the first/I-side winding.  AcLine's endpoint
    // shunt fields preserve that placement through taps and in dynamics.
    lnk->set("g1", magnetizingAdmittance.first);
    lnk->set("b1", magnetizingAdmittance.second);

    auto base = numeric_conversion<double>(strvec2[2], 0.0);

    if (impedanceType == 1) {
        lnk->set("r", resistance);
        lnk->set("x", reactance);
    } else if (impedanceType == 2) {
        if (vn2 != 0.0) {
            const auto secondaryResistance =
                resistance * opt.base / base * (vn2 / bv2) * (vn2 / bv2);
            const auto secondaryReactance = reactance * opt.base / base * (vn2 / bv2) * (vn2 / bv2);
            lnk->set("r", secondaryResistance);
            lnk->set("x", secondaryReactance);
        }

        // lnk->set("r", R*base/opt.base*(vn2/bv2)*(vn2/bv2));
        // lnk->set("x", X*base/opt.base*(vn2/bv2)*(vn2/bv2));
    } else {
    }
    // get line capacitance

    auto status = gmlc::utilities::numConv<int>(strvec[11]);
    if (status == 0) {
        lnk->disable();
    } else if (status > 1) {
        // TODO(phlpt): Handle the other conditions for three-way transformers.
    }

    // TODO(phlpt): Get the other parameters; not critical for power flow.
    auto tap = numeric_conversion<double>(strvec3[0], 0.0);

    const int tapcode = gmlc::utilities::numConv<int>(strvec[4]);
    if (tapcode == 2) {
        auto wv2 = numeric_conversion<double>(strvec4[0], 0.0);
        tap = (tap / bv1 / (wv2 / bv2));
    } else if (tapcode == 3) {
        if (vn1 == 0.0) {
            vn1 = bv1;
        }
        if (vn2 == 0.0) {
            vn2 = bv2;
        }
        tap = tap * (vn1 / bv1) / (vn2 / bv2);
    }

    if (tap != 0) {
        lnk->set("tap", tap);
    }

    auto angle = numeric_conversion<double>(strvec3[2], 0.0);
    if (angle != 0) {
        lnk->set("tapangle", angle, deg);
    }

    // get the ratings
    auto ratA = numeric_conversion<double>(strvec3[3], 0.0);
    auto ratB = numeric_conversion<double>(strvec3[4], 0.0);
    auto ratC = numeric_conversion<double>(strvec3[5], 0.0);

    if (ratA != 0.0) {
        lnk->set("ratinga", ratA, MW);
    }
    if (ratB != 0.0 && ratB != ratA) {
        lnk->set("ratingb", ratB, MW);
    }
    if (ratC != 0.0 && ratC != ratB && ratC != ratA) {
        lnk->set("ratingc", ratC, MW);
    }
    // now get the stuff for the adjustable transformers
    // SGS set this for adjustable transformers....is this correct?
    if (controlCode > 0 && !fixedV35Control && adjTX != nullptr) {
        auto cbus = numeric_conversion<int>(strvec3[7 + windingControlOffset], 0);
        if (cbus != 0) {
            const auto controlBusNumber = std::abs(cbus);
            if ((controlBusNumber <= 0) ||
                std::cmp_greater_equal(static_cast<size_t>(controlBusNumber), busList.size()) ||
                (busList[controlBusNumber] == nullptr)) {
                throw std::runtime_error("invalid transformer control bus " + std::to_string(cbus) +
                                         " for transformer " + lnk->getName());
            }
            if (controlBusNumber == ind1) {
                adjTX->setControlBus(1);
            } else if (controlBusNumber == ind2) {
                adjTX->setControlBus(2);
            }

            else {
                adjTX->setControlBus(busList[controlBusNumber]);
            }
            if (cbus < 0) {
                // PSS/E uses a negative CONT bus number to reverse the
                // measured/control direction.
                adjTX->set("direction", -1);
            }

            if (tapcode == 2) {
                if (controlBusNumber == ind1) {
                    auto tap1 = (bus1->getVoltage() / bus2->getVoltage());
                    [[maybe_unused]] auto tap2 = (bus1->getVoltage() / (vn1 / bv1));
                    auto tap3 = (bus1->getVoltage() / (vn2 / bv2));
                    [[maybe_unused]] auto tap4 = ((vn1 / bv1) / bus2->getVoltage());

                    [[maybe_unused]] auto tap5 = (bus2->getVoltage() / bus1->getVoltage());
                    [[maybe_unused]] auto tap6 = (bus2->getVoltage() / (vn2 / bv2));
                    [[maybe_unused]] auto tap7 = (bus2->getVoltage() / (vn1 / bv1));
                    [[maybe_unused]] auto tap8 = ((vn2 / bv2) / bus1->getVoltage());

                    auto tap9 = (tap1 + tap3) / 2;
                    if (tap9 != 0) {
                        lnk->set("tap", tap9);
                    }
                }
            }
        }

        resistance = numeric_conversion<double>(strvec3[8 + windingTailOffset], 0.0);
        reactance = numeric_conversion<double>(strvec3[9 + windingTailOffset], 0.0);

        if (controlCode == 3) {
            if (resistance < reactance) {
                std::swap(resistance, reactance);
            }
            adjTX->set("maxtapangle", resistance, deg);
            adjTX->set("mintapangle", reactance, deg);
        } else {
            // RMA/RMI use the same voltage convention as WINDV1.  Do not use
            // the magnitude of RMI as a proxy for that convention: valid
            // per-unit limits can be greater than one, and NOMV1 is optional
            // (zero) for CW=1 records.  In particular, dividing a CW=1 limit
            // by NOMV1=0 creates NaN tap limits and poisons the power-flow
            // state during AdjustableTransformer initialization.
            if ((tapcode == 2) && (bv1 > 0.0)) {
                resistance /= bv1;
                reactance /= bv1;
            } else if ((tapcode == 3) && (vn1 > 0.0) && (bv1 > 0.0)) {
                resistance *= vn1 / bv1;
                reactance *= vn1 / bv1;
            }
            if (resistance < reactance) {
                std::swap(resistance, reactance);
            }
            adjTX->set("maxtap", resistance);
            adjTX->set("mintap", reactance);
        }

        resistance = numeric_conversion<double>(strvec3[10 + windingTailOffset], 0.0);
        reactance = numeric_conversion<double>(strvec3[11 + windingTailOffset], 0.0);
        if (resistance < reactance) {
            std::swap(resistance, reactance);
        }

        if (controlCode == 3) {
            adjTX->set("pmax", resistance, MW);
            adjTX->set("pmin", reactance, MW);
        } else if (controlCode == 2) {
            adjTX->set("qmax", resistance, MVAR);
            adjTX->set("qmin", reactance, MVAR);
        } else {
            adjTX->set("vmax", resistance);
            adjTX->set("vmin", reactance);
        }
        resistance = numeric_conversion<double>(strvec3[12 + windingTailOffset], 0.0);
        if (controlCode != 3) {
            adjTX->set("nsteps", resistance);
        }
    } else if (controlCode > 0 && !fixedV35Control) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "unsupported transformer control code " + std::to_string(controlCode) +
                              "; importing transformer as fixed");
    }
    return tline;
}

static int rawReadTX(CoreObject* parentObject,
                     stringVec& txlines,
                     std::vector<GridBus*>& busList,
                     BasicReaderInfo& opt,
                     const ImpedanceCorrectionTables& correctionTables)
{
    // GridBus *bus3;
    AcLine* lnk = nullptr;

    stringVec strvec5;
    auto strvec = splitline(txlines[0]);

    auto strvec2 = splitline(txlines[1]);
    auto strvec3 = splitline(txlines[2]);
    auto strvec4 = splitline(txlines[3]);

    std::string name;
    int ind1;
    int ind2;
    std::tie(name, ind1, ind2) =
        generateBranchName(strvec, busList, (opt.prefix.empty()) ? "tx_" : opt.prefix + "_tx_", 3);

    const int ind3 = gmlc::utilities::numConv<int>(strvec[2]);
    int tline = 4;
    if (ind3 != 0) {
        tline = 5;
        strvec5 = splitline(txlines[4]);
        rawReadThreeWindingTransformer(parentObject,
                                       strvec,
                                       strvec2,
                                       {strvec3, strvec4, strvec5},
                                       busList,
                                       opt,
                                       correctionTables);
        return tline;
    }

    auto* bus1 = busList[ind1];
    auto* bus2 = busList[ind2];
    const int code = gmlc::utilities::numConv<int>(strvec3[6]);
    const int controlCode = std::abs(code);
    switch (controlCode) {
        case 0:
        default:
            lnk = gLinkfactory->makeDirectObject(name);
            break;
        case 1:
            lnk = new links::AdjustableTransformer(name);
            lnk->set("mode", "voltage");
            break;
        case 2:
            lnk = new links::AdjustableTransformer(name);
            lnk->set("mode", "mvar");
            break;
        case 3:
            lnk = new links::AdjustableTransformer(name);
            lnk->set("mode", "mw");
            break;
    }
    auto* adjTX = dynamic_cast<links::AdjustableTransformer*>(lnk);
    if (code < 0 && adjTX != nullptr)  // account for negative code values
    {
        adjTX->set("mode", "manual");
    }
    lnk->set("basepower", opt.base);
    lnk->updateBus(bus1, 1);
    lnk->updateBus(bus2, 2);

    auto* linkParent = getReaderLinkParent(parentObject, lnk);
    try {
        linkParent->add(lnk);
    }
    catch (const ObjectAddFailure&) {
        // must be a parallel branch
        const auto& sub = lnk->getName();
        char suffix = 'a';
        while (lnk->isRoot()) {
            lnk->setName(sub + '_' + suffix);
            suffix = suffix + 1;
            try {
                linkParent->add(lnk);
            }
            catch (const ObjectAddFailure&) {
                if (suffix > 'z') {
                    throw;
                }
            }
        }
    }

    // skip the load flow area and loss zone and circuit for now

    // get the branch impedance

    auto resistance = numeric_conversion<double>(strvec2[0], 0.0);
    auto reactance = numeric_conversion<double>(strvec2[1], 0.0);
    const auto impedanceCorrection = correctionFactor(correctionTables,
                                                      numeric_conversion<int>(strvec3[13], 0),
                                                      numeric_conversion<double>(strvec3[2], 0.0));
    resistance *= impedanceCorrection;
    reactance *= impedanceCorrection;

    const auto windingCode = numeric_conversion<int>(strvec[4], 1);
    const auto impedanceCode = numeric_conversion<int>(strvec[5], 1);
    const auto windingBase =
        (strvec2.size() > 2U) ? numeric_conversion<double>(strvec2[2], opt.base) : opt.base;
    const auto nominalVoltage1 = numeric_conversion<double>(strvec3[1], 0.0);
    const auto nominalVoltage2 = numeric_conversion<double>(strvec4[1], 0.0);
    const auto busBaseVoltage1 = bus1->get("basevoltage");
    const auto busBaseVoltage2 = bus2->get("basevoltage");

    const auto magnetizingAdmittance =
        rawMagnetizingAdmittance(parentObject,
                                 numeric_conversion<int>(strvec[6], 1),
                                 numeric_conversion<double>(strvec[7], 0.0),
                                 numeric_conversion<double>(strvec[8], 0.0),
                                 opt.base);
    // PSS/E MAG1/MAG2 belong to the first/I-side winding.  AcLine's endpoint
    // shunt fields preserve that placement through taps and in dynamics.
    lnk->set("g1", magnetizingAdmittance.first);
    lnk->set("b1", magnetizingAdmittance.second);

    if ((impedanceCode == 2) || (impedanceCode == 3)) {
        if ((impedanceCode == 3) && (windingBase > 0.0)) {
            resistance /= windingBase * 1.0e6;
            reactance =
                std::sqrt(std::max((reactance * reactance) - (resistance * resistance), 0.0));
        }
        if (windingBase > 0.0) {
            const auto voltageScale = (nominalVoltage1 > 0.0 && busBaseVoltage1 > 0.0) ?
                nominalVoltage1 / busBaseVoltage1 :
                1.0;
            const auto impedanceScale = opt.base / windingBase * voltageScale * voltageScale;
            resistance *= impedanceScale;
            reactance *= impedanceScale;
        }
    }

    auto secondaryVoltageScale = 1.0;
    auto windingVoltage2 = numeric_conversion<double>(strvec4[0], 1.0);
    if (windingVoltage2 == 0.0) {
        windingVoltage2 = 1.0;
    }
    if (windingCode == 1) {
        secondaryVoltageScale = windingVoltage2;
    } else if ((windingCode == 2) && (busBaseVoltage2 > 0.0)) {
        secondaryVoltageScale = windingVoltage2 / busBaseVoltage2;
    } else if (windingCode == 3) {
        secondaryVoltageScale = (nominalVoltage2 > 0.0 && busBaseVoltage2 > 0.0) ?
            windingVoltage2 * nominalVoltage2 / busBaseVoltage2 :
            windingVoltage2;
    }
    resistance *= secondaryVoltageScale * secondaryVoltageScale;
    reactance *= secondaryVoltageScale * secondaryVoltageScale;

    lnk->set("r", resistance);
    lnk->set("x", reactance);
    // get line capacitance

    auto status = gmlc::utilities::numConv<int>(strvec[11]);
    if (status == 0) {
        lnk->disable();
    } else if (status > 1) {
        // TODO(phlpt): Handle the other conditions for three-way transformers.
    }

    // TODO(phlpt): Get the other parameters; not critical for power flow.
    auto tap = numeric_conversion<double>(strvec3[0], 0.0);
    tap /= windingVoltage2;
    if ((windingCode == 2) && (busBaseVoltage1 > 0.0) && (busBaseVoltage2 > 0.0)) {
        tap *= busBaseVoltage2 / busBaseVoltage1;
    } else if ((windingCode == 3) && (nominalVoltage1 > 0.0) && (nominalVoltage2 > 0.0) &&
               (busBaseVoltage1 > 0.0) && (busBaseVoltage2 > 0.0)) {
        tap *= nominalVoltage1 / nominalVoltage2 * busBaseVoltage2 / busBaseVoltage1;
    }
    if (tap != 0.0) {
        lnk->set("tap", tap);
    }
    auto val = numeric_conversion<double>(strvec3[2], 0.0);
    if (val != 0) {
        lnk->set("tapangle", val, deg);
    }
    // now get the stuff for the adjustable transformers
    // SGS set this for adjustable transformers....is this correct?
    if (controlCode > 0 && adjTX != nullptr) {
        auto cbus = numeric_conversion<int>(strvec3[7], 0);
        if (cbus != 0) {
            const auto controlBusNumber = std::abs(cbus);
            if ((controlBusNumber <= 0) ||
                std::cmp_greater_equal(static_cast<size_t>(controlBusNumber), busList.size()) ||
                (busList[controlBusNumber] == nullptr)) {
                throw std::runtime_error("invalid transformer control bus " + std::to_string(cbus) +
                                         " for transformer " + lnk->getName());
            }
            if (controlBusNumber == ind1) {
                adjTX->setControlBus(1);
            } else if (controlBusNumber == ind2) {
                adjTX->setControlBus(2);
            } else {
                adjTX->setControlBus(busList[controlBusNumber]);
            }
            if (cbus < 0) {
                // PSS/E uses a negative CONT bus number to reverse the
                // measured/control direction.
                adjTX->set("direction", -1);
            }
        }

        resistance = numeric_conversion<double>(strvec3[8], 0.0);
        reactance = numeric_conversion<double>(strvec3[9], 0.0);

        if (controlCode == 3) {
            if (resistance < reactance) {
                std::swap(resistance, reactance);
            }
            adjTX->set("maxtapangle", resistance, deg);
            adjTX->set("mintapangle", reactance, deg);
        } else {
            if ((windingCode == 2) && (busBaseVoltage1 > 0.0)) {
                resistance /= busBaseVoltage1;
                reactance /= busBaseVoltage1;
            } else if ((windingCode == 3) && (nominalVoltage1 > 0.0) && (busBaseVoltage1 > 0.0)) {
                resistance *= nominalVoltage1 / busBaseVoltage1;
                reactance *= nominalVoltage1 / busBaseVoltage1;
            }
            if (resistance < reactance) {
                std::swap(resistance, reactance);
            }
            adjTX->set("maxtap", resistance);
            adjTX->set("mintap", reactance);
        }
        if (opt.version >= 33) {
            resistance = numeric_conversion<double>(strvec3[12], 0.0);
            reactance = numeric_conversion<double>(strvec3[13], 0.0);
        } else {
            resistance = numeric_conversion<double>(strvec3[10], 0.0);
            reactance = numeric_conversion<double>(strvec3[11], 0.0);
        }
        if (resistance < reactance) {
            std::swap(resistance, reactance);
        }
        if (controlCode == 3) {
            adjTX->set("pmax", resistance, MW);
            adjTX->set("pmin", reactance, MW);
        } else if (controlCode == 2) {
            adjTX->set("qmax", resistance, MVAR);
            adjTX->set("qmin", reactance, MVAR);
        } else {
            adjTX->set("vmax", resistance);
            adjTX->set("vmin", reactance);
        }
        resistance = numeric_conversion<double>(strvec3[12], 0.0);
        if (controlCode != 3) {
            adjTX->set("nsteps", resistance);
        }
    } else if (controlCode > 0) {
        parentObject->log(parentObject,
                          PrintLevel::WARNING,
                          "unsupported transformer control code " + std::to_string(controlCode) +
                              "; importing transformer as fixed");
    }
    return tline;
}

// static int rawReadDCLine(CoreObject* /*parentObject*/,
//                          stringVec& /*txlines*/,
//                          std::vector<GridBus*>& /*busList*/,
//                          BasicReaderInfo& /*bri*/)
// {
//     return 0;
// }

static bool rawReadSwitchedShunt(CoreObject* parentObject,
                                 const std::string& line,
                                 std::vector<GridBus*>& busList,
                                 BasicReaderInfo& opt,
                                 std::unordered_map<int, loads::Svd*>& remoteControllers,
                                 RawContinuousShuntBanks& continuousBanks)
{
    auto strvec = splitline(line);

    const auto parsed = parseRawBusNumber<int>(strvec[0]);
    const auto index = parsed.value;
    if (!parsed || index <= 0 || std::cmp_greater_equal(index, busList.size()) ||
        busList[index] == nullptr) {
        throw std::runtime_error("Invalid bus number for switched shunt " + strvec[0]);
    }
    GridBus* rbus = nullptr;
    loads::Svd* loadObject = nullptr;
    double temp;

    loadObject = new loads::Svd();
    busList[index]->add(loadObject);

    auto mode = numeric_conversion<int>(strvec[1], 0);
    int shift = 0;
    int blockStart = 7;
    int adjustmentMethod = 0;
    bool inService = true;
    bool hasV35ShuntFields = false;
    // TODO(phlpt): Verify this logic; it may not be totally correct right now.
    // VERSION 32 has some ambiguity in the interpretation
    if (opt.version >= 32) {
        shift = 2;
        adjustmentMethod = numeric_conversion<int>(strvec[2], 0);
        // In PSS/E v32+, ADJM and STAT follow MODSW. An out-of-service
        // switched shunt must retain its BINIT value but must not participate
        // in voltage/reactive-power control.
        inService = (numeric_conversion<int>(strvec[3], 1) != 0);
    }
    // PSS/E v35 records add a quoted switched-shunt ID and NREG. Some exports
    // retain the older field-definition card, so identify the record layout
    // from the quoted ID rather than that card.
    if ((opt.version >= 35) && (strvec.size() > 11) && trim(strvec[1]).starts_with("'")) {
        hasV35ShuntFields = true;
        shift = 3;
        blockStart = 11;
        mode = numeric_conversion<int>(strvec[2], 0);
        adjustmentMethod = numeric_conversion<int>(strvec[3], 0);
        inService = (numeric_conversion<int>(strvec[4], 1) != 0);
    }
    auto high = numeric_conversion<double>(strvec[2 + shift], 0.0);
    auto low = numeric_conversion<double>(strvec[3 + shift], 0.0);
    const bool omittedBand = inService && (mode == 1 || mode == 2) && high == 0.0 && low == 0.0;
    if (omittedBand) {
        mode = 0;
    }
    // get the controlled bus
    auto cbus = numeric_conversion<int>(strvec[4 + shift], -1);
    const auto remoteParticipation =
        numeric_conversion<double>(strvec[hasV35ShuntFields ? 9U : static_cast<size_t>(5 + shift)],
                                   100.0);

    if (cbus < 0) {
        trimString(strvec[4 + shift]);
        if ((strvec[4 + shift] == "I") || strvec[4 + shift].empty()) {
            cbus = index;
        } else {
            rbus = static_cast<GridBus*>(parentObject->find(strvec[4 + shift]));
            if (rbus != nullptr) {
                cbus = rbus->getUserID();
            }
        }
    } else if (cbus == 0) {
        cbus = index;
    } else {
        if (std::cmp_greater_equal(static_cast<size_t>(cbus), busList.size()) ||
            (busList[cbus] == nullptr)) {
            throw std::runtime_error("Invalid remote control bus " + std::to_string(cbus) +
                                     " for switched shunt at bus " + std::to_string(index));
        }
        rbus = busList[cbus];
    }

    if (std::cmp_not_equal(cbus, index) && (rbus == nullptr)) {
        throw std::runtime_error("Remote control bus " + std::to_string(cbus) +
                                 " was not found for switched shunt at bus " +
                                 std::to_string(index));
    }

    if ((mode == 1 || mode == 2) && inService && std::cmp_not_equal(cbus, index)) {
        if (!std::isfinite(remoteParticipation) || remoteParticipation <= 0.0 ||
            remoteParticipation > 100.0) {
            throw std::runtime_error("invalid RMPCT " + std::to_string(remoteParticipation) +
                                     " for switched shunt at bus " + std::to_string(index) +
                                     " regulating bus " + std::to_string(cbus));
        }
        if (const auto existing = remoteControllers.find(cbus);
            existing != remoteControllers.end()) {
            throw std::runtime_error(
                "unsupported PSS/E RMPCT group on switched-shunt control bus " +
                std::to_string(cbus) + ": shunts at buses " +
                std::to_string(existing->second->getParent()->getUserID()) + " and " +
                std::to_string(index) +
                " share SWREM; grouped remote shunt participation is not implemented");
        }
        remoteControllers.emplace(cbus, loadObject);
    }

    loadObject->set("adjm", static_cast<double>(adjustmentMethod));

    switch (mode) {
        case 0:
            loadObject->set("mode", "manual");
            break;
        case 1:
            loadObject->set("mode", "stepped");
            loadObject->set("vmax", high);
            loadObject->set("vmin", low);
            if (std::cmp_not_equal(cbus, index)) {
                loadObject->setControlBus(rbus);
            }

            temp = remoteParticipation;
            if (temp > 0) {
                loadObject->set("participation", temp / 100.0);
            }
            break;
        case 2:
            loadObject->set("mode", "cont");
            loadObject->set("vmax", high);
            loadObject->set("vmin", low);
            if (std::cmp_not_equal(cbus, index)) {
                loadObject->setControlBus(rbus);
            }
            temp = remoteParticipation;
            if (temp > 0) {
                loadObject->set("participation", temp / 100.0);
            }
            break;
        case 3:
        case 4:
        case 5:
        case 6:
            loadObject->set("mode", "stepped");
            loadObject->set("control", "reactive");
            loadObject->set("qmax", high);
            loadObject->set("qmin", low);
            if (std::cmp_not_equal(cbus, index)) {
                loadObject->setControlBus(rbus);
            }
            break;
        default:
            loadObject->set("mode", "manual");
            break;
    }
    // load the switched shunt blocks
    if (opt.version <= 27) {
        blockStart = 5;
    } else if (opt.version >= 32 && blockStart == 7) {
        blockStart = 9;
    }
    const size_t ksize = strvec.size();
    const bool localContinuous = mode == 2 && inService && std::cmp_equal(cbus, index);
    std::vector<std::pair<int, double>> continuousBlocks;
    double minimumShunt = 0.0;
    double maximumShunt = 0.0;
    const auto addBlock = [&](int count, double susceptance) {
        loadObject->addBlock(count, -susceptance, MVAR);
        if (localContinuous) {
            continuousBlocks.emplace_back(count, -susceptance);
        }
        const auto blockRange = -count * susceptance;
        minimumShunt += (std::min)(0.0, blockRange);
        maximumShunt += (std::max)(0.0, blockRange);
    };
    if (hasV35ShuntFields) {
        // PSS/E v35 adds an initial status field (S_i) before each block's
        // step count and step susceptance: S_i, N_i, B_i.  The case's field
        // definition card may still show the older N_i, B_i pairs.
        for (size_t kk = blockStart + 1; kk + 2 < ksize; kk += 3) {
            const auto cnt = numeric_conversion<int>(strvec[kk + 1], 0);
            const auto block = numeric_conversion<double>(strvec[kk + 2], 0.0);
            if ((cnt > 0) && (block != 0.0)) {
                addBlock(cnt, block);
            } else {
                break;
            }
        }
    } else {
        for (size_t kk = blockStart + 1; kk + 1 < ksize; kk += 2) {
            const auto cnt = numeric_conversion<int>(strvec[kk], 0);
            const auto block = numeric_conversion<double>(strvec[kk + 1], 0.0);
            if ((cnt > 0) && (block != 0.0)) {
                addBlock(cnt, block);
            } else {
                break;
            }
        }
    }
    const double initialShunt = -numeric_conversion<double>(strvec[blockStart], 0.0);
    if (mode == 2 && minimumShunt < maximumShunt) {
        // A continuous shunt can use the inductive and capacitive blocks
        // independently. The sum of their signed sizes is not a limit.
        loadObject->set("qlow", minimumShunt, MVAR);
        loadObject->set("qhigh", maximumShunt, MVAR);
        if (localContinuous) {
            const auto [position, inserted] =
                continuousBanks.try_emplace(index,
                                            RawContinuousShuntBank{.mShunt = loadObject,
                                                                   .mInitial = initialShunt,
                                                                   .mBanks = {}});
            auto& combined = position->second;
            const auto target = (high >= low) ? (high + low) / 2.0 : 1.0;
            combined.mBanks.push_back(
                {.voltageTarget = target, .minimum = minimumShunt, .maximum = maximumShunt});
            if (!inserted) {
                // The bus balance determines the total susceptance. Model it
                // with one equation that retains each bank's voltage target.
                auto* bank = combined.mShunt;
                for (const auto& [count, susceptance] : continuousBlocks) {
                    bank->addBlock(count, susceptance, MVAR);
                }
                combined.mInitial += initialShunt;
                bank->configureContinuousBanks(combined.mBanks, MVAR);
                bank->ZipLoad::set("yq", combined.mInitial, MVAR);
                bank->setInitialReactivePower(combined.mInitial, MVAR);
                busList[index]->remove(loadObject);
                return omittedBand;
            }
        }
    }

    // BINIT is the present shunt susceptance, not a request to change the
    // discrete/continuous SVD setting.  Set it directly so voltage-controlled
    // records retain their PowerWorld/PSS/E initial reactive injection.
    loadObject->ZipLoad::set("yq", initialShunt, MVAR);
    loadObject->setInitialReactivePower(initialShunt, MVAR);
    if (!inService) {
        loadObject->disable();
    }
    return omittedBand;
}

}  // namespace griddyn
