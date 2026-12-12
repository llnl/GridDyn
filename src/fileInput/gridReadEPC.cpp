/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/string_viewConversion.h"
#include "griddyn/Generator.h"
#include "griddyn/GridArea.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/links/DcLink.h"
#include "griddyn/loads/Svd.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/simulation/GridSimulation.h"
#include "lccDcReader.h"
#include "readerHelper.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <compare>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace griddyn {

using gmlc::utilities::numeric_conversion;
using gmlc::utilities::string_viewVector;
using gmlc::utilities::string_viewOps::default_bracket_chars;
using gmlc::utilities::string_viewOps::delimiter_compression;
using gmlc::utilities::string_viewOps::removeQuotes;
using gmlc::utilities::string_viewOps::split;
using gmlc::utilities::string_viewOps::splitlineBracket;
using gmlc::utilities::string_viewOps::toIntSimple;
using gmlc::utilities::string_viewOps::trim;
using gmlc::utilities::stringOps::trimString;
using std::string_view;
using units::deg;
using units::km;
using units::MVAR;
using units::MW;
using units::pu;
using units::puMW;

namespace {
    using ImpedanceCorrectionTable = std::vector<std::pair<double, double>>;
    using ImpedanceCorrectionTables = std::unordered_map<int, ImpedanceCorrectionTable>;

    struct EpcContinuousShuntBank {
        loads::Svd* mShunt;
        double mVoltageBand;
        double mMinimum;
        double mMaximum;
    };
    using EpcContinuousShuntBanks =
        std::unordered_map<GridBus*, std::vector<EpcContinuousShuntBank>>;

    double correctionFactor(const ImpedanceCorrectionTables& tables, int tableId, double tap)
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
            std::lower_bound(points.begin(),
                             points.end(),
                             tap,
                             [](const auto& point, double value) { return point.first < value; });
        const auto lower = std::prev(upper);
        const auto fraction = (tap - lower->first) / (upper->first - lower->first);
        return lower->second + (fraction * (upper->second - lower->second));
    }

    int epcReadBus(GridBus* bus, string_view line, double base, const BasicReaderInfo& bri);
    void epcReadDCBus(DcBus* bus, string_view line, double base, const BasicReaderInfo& bri);
    void epcReadLoad(ZipLoad* load, string_view line, double base);
    void epcReadFixedShunt(ZipLoad* load, string_view line, double base);
    void epcReadSwitchShunt(string_view line,
                            const std::vector<GridBus*>& busList,
                            EpcContinuousShuntBanks& banks);
    void epcReadGen(Generator* gen, string_view line, double base);
    void epcReadBranch(CoreObject* parentObject,
                       string_view line,
                       double base,
                       std::vector<GridBus*>& busList,
                       const BasicReaderInfo& bri);
    void epcReadDCBranch(CoreObject* parentObject,
                         string_view line,
                         double base,
                         std::vector<DcBus*>& dcbusList,
                         const BasicReaderInfo& bri);
    void readEpcDcNetwork(CoreObject* parent,
                          const std::vector<GridBus*>& acBuses,
                          const std::vector<std::string>& dcBuses,
                          const std::vector<std::string>& dcLines,
                          const std::vector<std::string>& dcConverters,
                          double base,
                          const BasicReaderInfo& options);
    std::string generateLineName(const string_viewVector& svec, const std::string& prefix);
    void epcReadThreeWindingTX(CoreObject* parentObject,
                               const string_viewVector& fields,
                               double base,
                               std::vector<GridBus*>& busList,
                               const BasicReaderInfo& bri,
                               const ImpedanceCorrectionTables& correctionTables)
    {
        // EPC represents a three-winding transformer with an explicit
        // intermediate (star) bus.  Retain that bus rather than adding a
        // second artificial star point, and convert its three pairwise
        // leakage impedances into the three star legs.
        const std::array<int, 4> busNumbers{numeric_conversion<int>(fields[0], 0),
                                            numeric_conversion<int>(fields[3], 0),
                                            numeric_conversion<int>(fields[14], 0),
                                            numeric_conversion<int>(fields[17], 0)};
        for (const auto busNumber : busNumbers) {
            if ((busNumber <= 0) ||
                std::cmp_greater_equal(static_cast<size_t>(busNumber), busList.size()) ||
                (busList[busNumber - 1] == nullptr)) {
                std::cerr << "invalid EPC three-winding transformer bus\n";
                return;
            }
        }

        const auto status = numeric_conversion<int>(fields[8], 1);
        const auto baseMva = numeric_conversion<double>(fields[22], base);
        const auto scale = (baseMva > 0.0) ? base / baseMva : 1.0;
        const auto r12 = numeric_conversion<double>(fields[23], 0.0) * scale;
        const auto x12 = numeric_conversion<double>(fields[24], 0.0) * scale;
        const auto r13 = numeric_conversion<double>(fields[25], 0.0) * scale;
        const auto x13 = numeric_conversion<double>(fields[26], 0.0) * scale;
        const auto r23 = numeric_conversion<double>(fields[27], 0.0) * scale;
        const auto x23 = numeric_conversion<double>(fields[28], 0.0) * scale;
        std::array<double, 3> resistance{(r12 + r13 - r23) / 2.0,
                                         (r12 + r23 - r13) / 2.0,
                                         (r13 + r23 - r12) / 2.0};
        std::array<double, 3> reactance{(x12 + x13 - x23) / 2.0,
                                        (x12 + x23 - x13) / 2.0,
                                        (x13 + x23 - x12) / 2.0};
        const auto baseName =
            generateLineName(fields, (bri.prefix.empty()) ? "TX3_" : (bri.prefix + "_TX3_"));
        const std::array<GridBus*, 3> exterior{busList[busNumbers[0] - 1],
                                               busList[busNumbers[1] - 1],
                                               busList[busNumbers[3] - 1]};
        auto* starBus = busList[busNumbers[2] - 1];
        const std::array<double, 3> ratings{numeric_conversion<double>(fields[35], 0.0),
                                            numeric_conversion<double>(fields[78], 0.0),
                                            numeric_conversion<double>(fields[81], 0.0)};
        // EPC winding taps are relative to the winding nominal voltage.  GridDyn's
        // AcLine tap is on the connected buses' per-unit voltage bases, so include
        // the nominal-to-terminal-base conversion.  These are normally identical,
        // but the ACTIVSg10k Glasgow transformer has a 345-kV winding nominal on a
        // 138-kV terminal and therefore stores 0.4 in EPC for a 1.0 per-unit tap.
        const std::array<double, 3> terminalBaseKv{numeric_conversion<double>(fields[2], 0.0),
                                                   numeric_conversion<double>(fields[5], 0.0),
                                                   numeric_conversion<double>(fields[19], 0.0)};
        const std::array<double, 3> windingNominalKv{numeric_conversion<double>(fields[29], 0.0),
                                                     numeric_conversion<double>(fields[30], 0.0),
                                                     numeric_conversion<double>(fields[31], 0.0)};
        std::array<double, 3> taps{numeric_conversion<double>(fields[45], 1.0),
                                   numeric_conversion<double>(fields[46], 1.0),
                                   numeric_conversion<double>(fields[47], 1.0)};
        for (size_t kk = 0; kk < taps.size(); ++kk) {
            if ((terminalBaseKv[kk] > 0.0) && (windingNominalKv[kk] > 0.0)) {
                taps[kk] *= windingNominalKv[kk] / terminalBaseKv[kk];
            }
        }
        const std::array<double, 3> tapAngles{numeric_conversion<double>(fields[32], 0.0),
                                              numeric_conversion<double>(fields[33], 0.0),
                                              numeric_conversion<double>(fields[34], 0.0)};
        const auto impedanceCorrection = correctionFactor(correctionTables,
                                                          numeric_conversion<int>(fields[13], 0),
                                                          tapAngles[0]);
        resistance[0] *= impedanceCorrection;
        reactance[0] *= impedanceCorrection;

        for (size_t kk = 0; kk < exterior.size(); ++kk) {
            auto* leg = new AcLine(baseName + "_w" + std::to_string(kk + 1));
            leg->set("basepower", base);
            leg->updateBus(exterior[kk], 1);
            leg->updateBus(starBus, 2);
            leg->set("r", resistance[kk]);
            leg->set("x", reactance[kk]);
            if (taps[kk] != 0.0) {
                leg->set("tap", taps[kk]);
            }
            if (tapAngles[kk] != 0.0) {
                leg->set("tapangle", tapAngles[kk], deg);
            }
            if (ratings[kk] != 0.0) {
                leg->set("ratinga", ratings[kk], MW);
            }
            if (status == 0) {
                leg->disable();
            }
            addToParentWithRename(leg, getReaderLinkParent(parentObject, leg));
        }
    }

    void epcReadTX(CoreObject* parentObject,
                   string_view line,
                   double base,
                   std::vector<GridBus*>& busList,
                   const BasicReaderInfo& bri,
                   const ImpedanceCorrectionTables& correctionTables);

    double epcReadSolutionParamters(CoreObject* parentObject, string_view line);

    bool nextLine(std::ifstream& file, std::string& line)
    {
        bool ret = true;
        while (ret) {
            if (std::getline(file, line)) {
                if (line.empty()) {
                    continue;
                }
                if (line[0] == '#')  // ignore comment lines
                {
                    continue;
                }
                trimString(line);
                if (line.empty())  // continue over empty lines
                {
                    continue;
                }
                while (line.back() == '/')  // get line continuation
                {
                    line.pop_back();
                    std::string temp1;
                    if (std::getline(file, temp1)) {
                        line += " " + temp1;
                    } else {
                        ret = false;
                    }
                }
            } else {
                ret = false;
            }
            break;
        }
        return ret;
    }

    int getSectionCount(string_view line)
    {
        auto bbegin = line.find_first_of('[');
        int cnt = -1;
        if (bbegin != std::string_view::npos) {
            auto bend = line.find_first_of(']', bbegin);
            if ((bend != std::string_view::npos) && (bend > bbegin + 1)) {
                const auto countText = trim(line.substr(bbegin + 1, bend - bbegin - 1));
                if (!countText.empty()) {
                    cnt = numeric_conversion<int>(countText, 0);
                } else {
                    cnt = 0;
                }
            }
        }
        return cnt;
    }

    ImpedanceCorrectionTables readImpedanceCorrectionTables(const std::string& fileName)
    {
        ImpedanceCorrectionTables tables;
        auto file = openInputFile(fileName);
        std::string line;
        while (nextLine(file, line)) {
            if (!line.starts_with("z table data")) {
                continue;
            }
            const auto count = getSectionCount(line);
            for (int ii = 0; ii < count; ++ii) {
                if (!nextLine(file, line)) {
                    return tables;
                }
                const auto fields =
                    splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
                if (fields.size() < 5) {
                    continue;
                }
                const auto tableId = numeric_conversion<int>(fields[0], 0);
                ImpedanceCorrectionTable points;
                // EPC stores id, name, status, followed by tap/factor pairs.
                // Unused fixed-width slots are padded with 1.0/1.0; stop when
                // those values break the ascending tap sequence.
                for (size_t jj = 3; jj + 1 < fields.size(); jj += 2) {
                    const auto tap = numeric_conversion<double>(fields[jj], 0.0);
                    const auto factor = numeric_conversion<double>(fields[jj + 1], 1.0);
                    if (!points.empty() && (tap <= points.back().first)) {
                        break;
                    }
                    points.emplace_back(tap, factor);
                }
                if ((tableId != 0) && !points.empty()) {
                    tables.emplace(tableId, std::move(points));
                }
            }
            break;
        }
        return tables;
    }

    std::unordered_map<int, GridArea*> readEpcAreaDefinitions(CoreObject* parentObject,
                                                              const std::string& fileName,
                                                              const BasicReaderInfo& bri)
    {
        std::unordered_map<int, GridArea*> areas;
        auto file = openInputFile(fileName);
        std::string line;
        while (nextLine(file, line)) {
            const auto tokens = split(line, " \t");
            if ((tokens.size() < 2) || (tokens[0] != "area") || (tokens[1] != "data")) {
                continue;
            }
            const auto count = getSectionCount(line);
            for (int ii = 0; ii < count; ++ii) {
                if (!nextLine(file, line)) {
                    break;
                }
                const auto fields =
                    splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
                if (fields.empty()) {
                    continue;
                }
                const auto areaId = numeric_conversion<int>(fields[0], 0);
                if ((areaId <= 0) || areas.contains(areaId)) {
                    continue;
                }

                std::string areaName;
                if (fields.size() > 1) {
                    areaName = std::string{trim(removeQuotes(fields[1]))};
                }
                if (areaName.empty()) {
                    areaName = "AREA_" + std::to_string(areaId);
                }
                if (!bri.prefix.empty()) {
                    areaName.insert(0, bri.prefix);
                    areaName.insert(bri.prefix.size(), 1, '_');
                }
                auto* area = new GridArea(areaName);
                try {
                    parentObject->add(area);
                }
                catch (const ObjectAddFailure&) {
                    addToParentWithRename(area, parentObject);
                }
                areas.emplace(areaId, area);
            }
            break;
        }
        return areas;
    }

    struct EpcPreparseData {
        ImpedanceCorrectionTables mImpedanceCorrectionTables;
        std::unordered_map<int, GridArea*> mAreas;
    };

    EpcPreparseData preparseEpcFile(CoreObject* parentObject,
                                    const std::string& fileName,
                                    const BasicReaderInfo& bri)
    {
        return EpcPreparseData{.mImpedanceCorrectionTables =
                                   readImpedanceCorrectionTables(fileName),
                               .mAreas = readEpcAreaDefinitions(parentObject, fileName, bri)};
    }

    int getLineIndex(string_view line)
    {
        gmlc::utilities::string_viewOps::trimString(line);
        auto pos = line.find_first_not_of("0123456789");
        return numeric_conversion<int>(line.substr(0, pos), -1);
    }

    void ignoreSection(std::string line, std::ifstream& file)
    {
        int cnt = getSectionCount(line);

        int bcount = 0;
        if (cnt < 0) {
            cnt = kBigINT;
        }
        while (bcount < cnt) {
            nextLine(file, line);
            const int index = getLineIndex(line);
            if (index < 0) {
            }
            ++bcount;
        }
    }

    void processSection(std::string line,
                        std::ifstream& file,
                        const std::function<void(string_view)>& func)
    {
        int cnt = getSectionCount(line);

        int bcount = 0;
        if (cnt < 0) {
            cnt = kBigINT;
        }
        while (bcount < cnt) {
            if (!nextLine(file, line)) {
                break;
            }
            const int index = getLineIndex(line);
            if (index < 0) {
            }
            ++bcount;
            func(line);
        }
    }

    template<class X>
    void processSectionObject(std::string line,
                              std::ifstream& file,
                              const std::string& oname,
                              std::vector<GridBus*>& busList,
                              const std::function<void(X*, string_view)>& func)
    {
        int cnt = getSectionCount(line);

        int bcount = 0;
        if (cnt < 0) {
            cnt = kBigINT;
        }
        while (bcount < cnt) {
            if (!nextLine(file, line)) {
                break;
            }
            const int index = getLineIndex(line);
            if (index < 0) {
            }
            ++bcount;

            if (std::cmp_greater(index, busList.size())) {
                std::cerr << "Invalid bus number for " << oname << " " << index << '\n';
            }
            if (busList[index - 1] == nullptr) {
                std::cerr << "Invalid bus number for " << oname << " " << index << '\n';
            } else {
                auto* obj = new X();
                busList[index - 1]->add(obj);
                func(obj, line);
            }
        }
    }

}  // namespace

void loadEpc(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions)
{
    // EPC cases, like RAW cases, are normally loaded as a new top-level
    // network. Reset generated object names so repeated case loads in one
    // process retain stable generator matching for subsequent DYD imports.
    GridSimulation::resetObjectCounters();
    const auto& bri = readerOptions;
    const auto preparseData = preparseEpcFile(parentObject, fileName, bri);
    auto file = openInputFile(fileName);

    std::string temp1;  // temporary storage for substrings
    std::vector<GridBus*> busList;
    std::vector<std::string> dcBuses;
    std::vector<std::string> dcLines;
    std::vector<std::string> dcConverters;
    int index;
    double base = 100;
    int cnt;
    int bcount;

    /* Process the first line
    First card in file.
    */

    std::string line;  // line storage
    while (nextLine(file, line)) {
        auto tokens = split(line, " \t");
        if (tokens.empty()) {
            continue;
        }
        gmlc::utilities::string_viewOps::trimString(tokens[0]);
        if (tokens[0] == "title") {
            std::string title;
            while (std::getline(file, temp1)) {
                if (temp1.empty()) {
                    continue;
                }
                if (temp1[0] == '!') {
                    break;
                }
                title += temp1;
            }
            if (title.size() > 50) {
                parentObject->setName(std::string{trim(title.substr(0, 50))});
                parentObject->setDescription(title);
            } else {
                parentObject->setName(title);
            }
        } else if (tokens[0] == "comments") {
            std::string comments;
            while (std::getline(file, temp1)) {
                if (temp1.empty()) {
                    continue;
                }
                if (temp1[0] == '!') {
                    break;
                }
                comments += temp1;
            }
            trimString(comments);
            if (!comments.empty()) {
                parentObject->set("description", parentObject->getDescription() + comments);
            }
        } else if (tokens[0] == "bus") {
            cnt = getSectionCount(line);

            bcount = 0;
            if (cnt < 0) {
                cnt = kBigINT;
            } else if (std::cmp_greater(cnt, busList.size())) {
                busList.resize(cnt + 2);
            }
            while (bcount < cnt) {
                nextLine(file, line);
                index = getLineIndex(line);
                if (index < 0) {
                }
                ++bcount;
                if (std::cmp_greater(index, busList.size())) {
                    if (index < 100000000) {
                        busList.resize(static_cast<std::vector<GridBus*>::size_type>(
                                           static_cast<std::int64_t>(2) * index),
                                       nullptr);
                    } else {
                        std::cerr << "Bus index overload " << index << '\n';
                    }
                }
                if (busList[index - 1] == nullptr) {
                    busList[index - 1] = new AcBus();
                    // EPC stores bus numbers directly, and unlike many IEEE
                    // fixtures these numbers are not necessarily a dense
                    // 1-based sequence. Preserve the external number so DYD
                    // records and other user-ID lookups resolve to this bus.
                    busList[index - 1]->setUserID(static_cast<index_t>(index));
                    busList[index - 1]->set("basepower", base);
                    const auto areaId = epcReadBus(busList[index - 1], line, base, bri);
                    auto* busParent = parentObject;
                    if (const auto area = preparseData.mAreas.find(areaId);
                        area != preparseData.mAreas.end()) {
                        busParent = area->second;
                    }
                    try {
                        busParent->add(busList[index - 1]);
                    }
                    catch (const ObjectAddFailure&) {
                        addToParentWithRename(busList[index - 1], busParent);
                    }
                } else {
                    std::cerr << "Invalid bus code " << index << '\n';
                }
            }
        } else if (tokens[0] == "solution") {
            if (!nextLine(file, line)) {
                break;
            }
            while (!line.empty() && (line[0] != '!')) {
                if (line.starts_with("sbase")) {
                    base = epcReadSolutionParamters(parentObject, line);
                } else {
                    epcReadSolutionParamters(parentObject, line);
                }
                if (!nextLine(file, line)) {
                    break;
                }
            }
        } else if (tokens[0] == "branch") {
            processSection(line, file, [&](string_view config) {
                epcReadBranch(parentObject, config, base, busList, bri);
            });
        } else if (tokens[0] == "transformer") {
            processSection(line, file, [&](string_view config) {
                epcReadTX(parentObject,
                          config,
                          base,
                          busList,
                          bri,
                          preparseData.mImpedanceCorrectionTables);
            });
        } else if (tokens[0] == "generator") {
            if (bri.checkFlag(ASSUME_POWERFLOW_ONLY)) {
                processSectionObject<Generator>(
                    line, file, "generator", busList, [base](Generator* gen, string_view config) {
                        epcReadGen(gen, config, base);
                    });
            } else {
                processSectionObject<DynamicGenerator>(line,
                                                       file,
                                                       "generator",
                                                       busList,
                                                       [base](DynamicGenerator* gen,
                                                              string_view config) {
                                                           epcReadGen(gen, config, base);
                                                       });
            }
        } else if (tokens[0] == "load") {
            processSectionObject<ZipLoad>(
                line, file, "load", busList, [base](ZipLoad* load, string_view config) {
                    epcReadLoad(load, config, base);
                });
        } else if (tokens[0] == "shunt") {
            processSectionObject<ZipLoad>(
                line, file, "shunt", busList, [base](ZipLoad* load, string_view config) {
                    epcReadFixedShunt(load, config, base);
                });
        } else if (tokens[0] == "svd") {
            EpcContinuousShuntBanks banks;
            processSection(line, file, [&](string_view config) {
                epcReadSwitchShunt(config, busList, banks);
            });
        } else if ((tokens[0] == "area") || (tokens[0] == "zone") || (tokens[0] == "interface") ||
                   (tokens[0] == "substation") || (tokens[0] == "ba") || (tokens[0] == "z") ||
                   (tokens[0] == "gcd") || (tokens[0] == "owner") || (tokens[0] == "transaction") ||
                   (tokens[0] == "qtable")) {
            ignoreSection(line, file);
        } else if ((tokens[0] == "injgroup") || (tokens[0] == "injgrpelem")) {
            // PowerWorld injection-group definitions and memberships are
            // organizational/dispatch metadata. Empty sections are common in
            // EPC exports and carry no electrical data, so accept them
            // silently. Preserve a diagnostic when an actual group definition
            // or membership would be discarded.
            if (getSectionCount(line) != 0) {
                std::cerr << "unsupported nonempty EPC section " << tokens[0] << '\n';
            }
            ignoreSection(line, file);
        } else if (tokens[0] == "dc") {
            if (tokens.size() < 2) {
                std::cerr << "invalid dc section header\n";
                continue;
            }
            std::vector<std::string>* records = nullptr;
            if (tokens[1] == "bus") {
                records = &dcBuses;
            } else if (tokens[1] == "line") {
                records = &dcLines;
            } else if (tokens[1] == "converter") {
                records = &dcConverters;
            }
            if (records != nullptr) {
                processSection(line, file, [&](string_view record) {
                    records->emplace_back(record);
                });
            }
        } else if (tokens[0] == "end") {
            break;
        } else {
            std::cerr << "unrecognized token " << tokens[0] << '\n';
        }
    }
    readEpcDcNetwork(parentObject, busList, dcBuses, dcLines, dcConverters, base, bri);
    file.close();
}

/**
tap
<1 or 0>
TCUL adjustment flag
phas
<1 or 0>
Phase shifter adjustment flag
area
<1 or 0>
Area interchange control flag
Svd
<1 or 0>
Control shunt adjustment flag
dctap
<1 or 0>
DC converter control flag
gcd
<1 or 0>
GCD control flag
jump
<value>
Jumper threshold impedance, pu
toler
<value>
Newton solution tolerance, MVA
sbase
<value>
System base, MVA
*/

namespace {

    double epcReadSolutionParamters(CoreObject* parentObject, string_view line)
    {
        auto tokens = split(line, " ", delimiter_compression::on);
        if (tokens.size() < 2) {
            std::cerr << "invalid solution parameter line\n";
            return 0.0;
        }
        auto val = numeric_conversion<double>(tokens[1], 0.0);
        if ((tokens[0] == "tap") || (tokens[0] == "phas") || (tokens[0] == "area") ||
            (tokens[0] == "svd") || (tokens[0] == "dctap") || (tokens[0] == "gcd") ||
            (tokens[0] == "jump")) {
        } else if (tokens[0] == "toler") {
            parentObject->set("tolerance", val);
        } else if (tokens[0] == "sbase") {
            parentObject->set("basepower", val);
        } else {
            std::cerr << "unknown solution parameter\n";
        }

        return val;
    }

    int epcReadBus(GridBus* bus, string_view line, double /*base*/, const BasicReaderInfo& bri)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 11) {
            std::cerr << "invalid epc bus record\n";
            return 0;
        }
        // get the bus name
        auto temp = strvec[0];
        std::string temp2 = std::string{trim(removeQuotes(strvec[1]))};

        if (bri.prefix.empty()) {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = "BUS_" + std::string{temp};
            }
        } else {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = bri.prefix + '_' + std::string{temp};
            } else {
                temp2 = bri.prefix + '_' + temp2;
            }
        }
        bus->setName(temp2);

        // get the localBaseVoltage
        auto baseVoltage = numeric_conversion<double>(strvec[2], -1.0);
        if (baseVoltage > 0.0) {
            bus->set("basevoltage", baseVoltage);
        }

        // Newer PowerWorld EPC exports include an owner/status pair between
        // base kV and the ':' data separator.  The established layout begins
        // directly with the bus type.  Select the common fields relative to
        // that separator so both layouts parse identically.
        size_t dataOffset = 3;
        if (strvec.size() > 12 && trim(removeQuotes(strvec[3])).empty()) {
            dataOffset = 5;
        }

        auto type = numeric_conversion<int>(strvec[dataOffset], 1);

        switch (type) {
            case 1:
                temp = "PQ";
                break;
            case 2:
            case -2:
                temp = "PV";
                break;
            case 0:
                temp = "swing";
                break;
            default:
                temp = "PQ";
                break;
        }
        bus->set("type", std::string{temp});
        // skip the load flow area and loss zone for now
        // skip the owner information
        // get the voltage and angle specifications
        auto voltageMagnitude = numeric_conversion<double>(strvec[dataOffset + 1], 0.0);
        if (voltageMagnitude != 0) {
            bus->set("vtarget", voltageMagnitude);
        }
        voltageMagnitude = numeric_conversion<double>(strvec[dataOffset + 2], 0.0);
        auto voltageAngle = numeric_conversion<double>(strvec[dataOffset + 3], 0.0);
        if (voltageAngle != 0) {
            bus->set("angle", voltageAngle, deg);
        }
        if (voltageMagnitude != 0) {
            bus->set("voltage", voltageMagnitude);
        }

        const auto area = numeric_conversion<int>(strvec[dataOffset + 4], 0);
        auto zone = numeric_conversion<int>(strvec[dataOffset + 5], 0);
        if (zone != 0) {
            bus->set("zone", static_cast<double>(zone));
        }
        voltageMagnitude = numeric_conversion<double>(strvec[dataOffset + 6], 0.0);
        voltageAngle = numeric_conversion<double>(strvec[dataOffset + 7], 0.0);
        if (voltageAngle != 0) {
            bus->set("vmin", voltageAngle);
        }
        if (voltageMagnitude != 0) {
            bus->set("vmax", voltageMagnitude);
        }
        return area;
    }

    void epcReadDCBus(DcBus* bus, string_view line, double /*base*/, const BasicReaderInfo& bri)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 8) {
            std::cerr << "invalid epc dc bus record\n";
            return;
        }
        // get the bus name
        auto temp = strvec[0];
        std::string temp2 = std::string{trim(removeQuotes(strvec[1]))};

        if (bri.prefix.empty()) {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = "BUS_" + std::string{temp};
            }
        } else {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = bri.prefix + '_' + std::string{temp};
            } else {
                temp2 = bri.prefix + '_' + temp2;
            }
        }
        bus->setName(temp2);

        // get the localBaseVoltage
        auto baseVoltage = numeric_conversion<double>(strvec[2], -1.0);
        if (baseVoltage > 0.0) {
            bus->set("basevoltage", baseVoltage);
        }
        auto type = numeric_conversion<int>(strvec[3], 1);
        switch (type) {
            case 1:
                temp = "PQ";
                break;
            case 2:
            case -2:
                temp = "PV";
                break;
            case 0:
                temp = "swing";
                break;
            default:
                temp = "PQ";
                break;
        }
        bus->set("type", std::string{temp});

        // skip the load flow area and loss zone for now
        // skip the owner information
        // get the voltage and angle specifications
        auto voltageMagnitude = numeric_conversion<double>(strvec[7], 0.0);
        if (voltageMagnitude != 0) {
            bus->set("voltage", voltageMagnitude);
        }

        // auto area = numeric_conversion<int>(strvec[7], 0);
        auto zone = numeric_conversion<int>(strvec[4], 0);
        if (zone != 0) {
            bus->set("zone", static_cast<double>(zone));
        }
    }

    // #load data  [10485]          id   ------------long_id_------------     st      mw      mvar
    // mw_i
    //  mvar_i
    //  mw_z      mvar_z  ar zone  date_in date_out pid N own sdmon nonc ithbus ithflag
    void epcReadLoad(ZipLoad* load, string_view line, double /*base*/)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 12) {
            std::cerr << "invalid epc load record\n";
            return;
        }

        // get the load index and name
        std::string prefix = load->getParent()->getName() + "_Load";
        if (!strvec[3].empty()) {
            prefix += '_' + std::string{strvec[3]};
        }
        load->setName(prefix);
        auto longId = trim(removeQuotes(strvec[4]));
        if (!longId.empty()) {
            load->setDescription(std::string{longId});
        }
        // get the status
        const int status = toIntSimple(strvec[5]);
        if (status == 0) {
            load->disable();
        }
        // skip the area and zone information for now

        // get the constant power part of the load
        auto activePower = numeric_conversion<double>(strvec[6], 0.0);
        auto reactivePower = numeric_conversion<double>(strvec[7], 0.0);
        if (activePower != 0.0) {
            load->set("p", activePower, MW);
        }
        if (reactivePower != 0.0) {
            load->set("q", reactivePower, MVAR);
        }
        // get the constant current part of the load
        activePower = numeric_conversion<double>(strvec[8], 0.0);
        reactivePower = numeric_conversion<double>(strvec[9], 0.0);
        if (activePower != 0.0) {
            load->set("ip", activePower, MW);
        }
        if (reactivePower != 0.0) {
            load->set("iq", reactivePower, MVAR);
        }
        // get the impedance part of the load
        // note:: in PU power units, need to convert to Pu resistance
        activePower = numeric_conversion<double>(strvec[10], 0.0);
        reactivePower = numeric_conversion<double>(strvec[11], 0.0);
        if (activePower != 0.0) {
            load->set("r", activePower, MW);
        }
        if (reactivePower != 0.0) {
            load->set("x", reactivePower, MVAR);
        }
        // ignore the owner field
    }

    // #shunt data  [1988]         id                               ck  se  long_id_     st ar zone
    // pu_mw
    //  pu_mvar
    //  date_in date_out pid N own part1 own part2 own part3 own part4 --num--  --name--  --kv--

    void epcReadFixedShunt(ZipLoad* load, string_view line, double /*base*/)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 15) {
            std::cerr << "invalid epc shunt record\n";
            return;
        }

        load->setFixedShunt();

        // get the load index and name
        std::string prefix = load->getParent()->getName() + "_Shunt";
        if (!strvec[7].empty()) {
            prefix += '_' + std::string{trim(strvec[7])};
        }

        auto longId = trim(removeQuotes(strvec[4]));
        if (!longId.empty()) {
            load->setDescription(std::string{longId});
        }

        load->setName(prefix);

        // get the status
        const int status = toIntSimple(strvec[10]);
        if (status == 0) {
            load->disable();
        }
        // skip the area and zone information for now

        // get the constant power part of the load
        auto activePower = numeric_conversion<double>(strvec[13], 0.0);
        auto reactivePower = numeric_conversion<double>(strvec[14], 0.0);
        if (activePower != 0.0) {
            load->set("yp", activePower, puMW);
        }
        if (reactivePower != 0.0) {
            load->set("yq", -reactivePower, puMW);
        }
    }

    // #Svd data[1253]            id  ------------long_id_------------  st ty --no-- - reg_name
    //  ar zone      g      b  min_c  max_c  vband   bmin   bmax  date_in date_out pid N
    //  own part1 own part2 own part3 own part4
    void epcReadSwitchShunt(string_view line,
                            const std::vector<GridBus*>& busList,
                            EpcContinuousShuntBanks& banks)
    {
        auto strvec = splitlineBracket(line, " ", default_bracket_chars, delimiter_compression::on);
        const auto vectorSize = strvec.size();
        if (vectorSize < 11) {
            std::cerr << "invalid epc svd record\n";
            return;
        }
        const auto index = numeric_conversion<int>(strvec[0], 0);
        auto* terminal =
            index > 0 && std::cmp_less_equal(index, busList.size()) ? busList[index - 1] : nullptr;
        if (terminal == nullptr) {
            std::cerr << "Invalid bus number for EPC SVD " << index << '\n';
            return;
        }

        size_t offset = 2;
        while ((offset < vectorSize) && (strvec[offset] != ":")) {
            ++offset;
        }
        if ((offset >= vectorSize) || (offset + 8 >= vectorSize)) {
            std::cerr << "invalid epc svd field layout\n";
            return;
        }
        auto load = std::make_unique<loads::Svd>();
        auto prefix = terminal->getName() + "_svd";
        if (terminal->find(prefix) != nullptr) {
            prefix += '_' + std::string(trim(removeQuotes(strvec[3])));
        }
        load->setName(prefix);
        const auto longId = trim(removeQuotes(strvec[1]));
        if (!longId.empty()) {
            load->setDescription(std::string{longId});
        }

        // get the status
        const int status = toIntSimple(strvec[offset + 1]);
        if (status == 0) {
            load->disable();
        }
        // skip the area and zone information for now

        const auto cbus = numeric_conversion<int>(strvec[offset + 3], -1);
        auto* rbus = terminal;
        if (cbus > 0) {
            rbus = std::cmp_less_equal(cbus, busList.size()) ? busList[cbus - 1] : nullptr;
        }
        const int mode = toIntSimple(strvec[offset + 2]);
        double high;
        double low;
        int bsize = 6;
        switch (mode) {
            case 0:
                load->set("mode", "manual");
                bsize = 4;
                break;
            case 1:
                load->set("mode", "stepped");
                // ld->set("vmax", high);
                // ld->set("vmin", low);
                if (rbus != nullptr) {
                    load->setControlBus(rbus);
                }

                break;
            case 2:
                bsize = 4;
                load->set("mode", "cont");
                //    ld->set("vmax", high);
                //    ld->set("vmin", low);
                if (rbus != nullptr) {
                    load->setControlBus(rbus);
                }
                break;
            case 3:
                load->set("mode", "stepped");
                load->set("control", "reactive");
                //    ld->set("qmax", high);
                //    ld->set("qmin", low);
                if (rbus != nullptr) {
                    load->setControlBus(rbus);
                }
                break;
            case 4:
                load->set("mode", "stepped");
                load->set("control", "reactive");
                high = numeric_conversion<double>(strvec[vectorSize - 5], 0.0);
                low = numeric_conversion<double>(strvec[vectorSize - 6], 0.0);
                load->set("qmax", high);
                load->set("qmin", low);
                if (rbus != nullptr) {
                    load->setControlBus(rbus);
                }
                // TODO(phlpt): Handle the unusual PT load target object condition.
                break;
            case 5:
            case 6:
                load->set("mode", "stepped");
                load->set("control", "reactive");
                //    ld->set("qmax", high);
                //    ld->set("qmin", low);
                if (rbus != nullptr) {
                    load->setControlBus(rbus);
                }
                // TODO(phlpt): Handle the unusual PT load target object condition.
                break;
            default:
                load->set("mode", "manual");
                break;
        }
        // load the switched shunt blocks

        for (size_t kk = offset + 26; kk < vectorSize - bsize; kk += 2) {
            auto cnt = numeric_conversion<int>(strvec[kk], 0);
            auto block = numeric_conversion<double>(strvec[kk + 1], 0.0);
            if ((cnt > 0) && (block != 0.0)) {
                load->addBlock(cnt, -block, pu);
            } else {
                break;
            }
        }
        // set the initial value
        // The SVD fields after the ':' include conductance followed by the
        // initial susceptance.  The old offset read conductance, leaving all
        // capacitive shunts at zero.
        auto initVal = numeric_conversion<double>(strvec[offset + 9], 0.0);

        // For a manual shunt, preserve the EPC's initial susceptance directly.
        // Svd::set("yq", ...) interprets the value as a requested block setting;
        // that is not valid when the record has no block table.
        load->ZipLoad::set("yq", -initVal, pu);

        if (mode == 2 && rbus != nullptr && offset + 14 < vectorSize) {
            const auto voltageBand = numeric_conversion<double>(strvec[offset + 12], -1.0);
            if (std::isfinite(voltageBand) && voltageBand >= 0.0) {
                const auto target = rbus->get("vtarget");
                load->set("vmin", target - voltageBand);
                load->set("vmax", target + voltageBand);
            }
            const auto bmin = numeric_conversion<double>(strvec[offset + 13], 0.0);
            const auto bmax = numeric_conversion<double>(strvec[offset + 14], 0.0);
            const auto conductance = numeric_conversion<double>(strvec[offset + 8], 0.0);
            load->ZipLoad::set("yp", conductance, pu);
            if (std::isfinite(bmin) && std::isfinite(bmax) && bmin < bmax) {
                load->set("qlow", -bmax, pu);
                load->set("qhigh", -bmin, pu);
                if (status != 0 && rbus == terminal) {
                    auto& localBanks = banks[terminal];
                    const auto existing = std::ranges::find(localBanks,
                                                            voltageBand,
                                                            &EpcContinuousShuntBank::mVoltageBand);
                    if (existing != localBanks.end()) {
                        // Co-located continuous shunts with the same voltage band
                        // supply a single adjustable susceptance to the bus.
                        auto* bank = existing->mShunt;
                        existing->mMinimum -= bmax;
                        existing->mMaximum -= bmin;
                        bank->set("qlow", existing->mMinimum, pu);
                        bank->set("qhigh", existing->mMaximum, pu);
                        bank->ZipLoad::set("yq", bank->get("yq", pu) - initVal, pu);
                        bank->ZipLoad::set("yp", bank->get("yp", pu) + conductance, pu);
                        return;
                    }
                    localBanks.push_back({.mShunt = load.get(),
                                          .mVoltageBand = voltageBand,
                                          .mMinimum = -bmax,
                                          .mMaximum = -bmin});
                }
            }
        }
        terminal->add(load.get());
        std::ignore = load.release();
    }
    // #generator data  [XXX]    id   ------------long_id_------------    st ---no--     reg_name
    // prf qrf
    //  ar
    //  zone   pgen   pmax   pmin   qgen   qmax   qmin   mbase   cmp_r cmp_x gen_r gen_x hbus tbus
    //  date_in date_out pid N
    // #-rtran -xtran -gtap- ow1 part1 ow2 part2 ow3 part3 ow4 part4 ow5 part5 ow6 part6 ow7 part7
    // ow8
    //  part8 gov agc
    //  disp basld air turb qtab pmax2 sdmon

    void epcReadGen(Generator* gen, string_view line, double /*base*/)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 24) {
            std::cerr << "invalid epc generator record\n";
            return;
        }

        // get the gen index and name
        std::string prefix = gen->getParent()->getName() + "_Gen";
        const auto generatorId = trim(removeQuotes(strvec[3]));
        if (!generatorId.empty()) {
            prefix += '_' + std::string{generatorId};
        }
        if (!trim(removeQuotes(strvec[4])).empty()) {
            gen->setName(std::string{trim(removeQuotes(strvec[4]))});
        } else {
            gen->setName(prefix);
        }

        // get the status
        const int status = toIntSimple(strvec[5]);
        if (status == 0) {
            gen->disable();
        }

        // get the power generation
        auto activePower = numeric_conversion<double>(strvec[13], 0.0);
        auto reactivePower = numeric_conversion<double>(strvec[16], 0.0);
        if (activePower != 0.0) {
            gen->set("p", activePower, MW);
        }
        if (reactivePower != 0.0) {
            gen->set("q", reactivePower, MVAR);
        }
        // get the Pmax and Pmin
        activePower = numeric_conversion<double>(strvec[14], 0.0);
        reactivePower = numeric_conversion<double>(strvec[15], 0.0);
        if (activePower != 0.0) {
            gen->set("pmax", activePower, MW);
        }
        if (reactivePower != 0.0) {
            gen->set("pmin", reactivePower, MW);
        }
        // get the Qmax and Qmin
        activePower = numeric_conversion<double>(strvec[17], 0.0);
        reactivePower = numeric_conversion<double>(strvec[18], 0.0);
        // Preserve a one-sided zero limit, but treat a zero/zero pair as
        // omitted limits.  IEEE and legacy EPC exports use that pair for an
        // unconstrained swing generator; applying it literally would force
        // the unit to Q = 0.
        if ((activePower != 0.0) || (reactivePower != 0.0)) {
            gen->set("qmax", activePower, MVAR);
            gen->set("qmin", reactivePower, MVAR);
        }
        // get the machine base
        auto machineBase = numeric_conversion<double>(strvec[19], 0.0);
        gen->set("mbase", machineBase);

        machineBase = numeric_conversion<double>(strvec[22], 0.0);
        gen->set("rs", machineBase);

        machineBase = numeric_conversion<double>(strvec[23], 0.0);
        gen->set("xs", machineBase);

        auto rbus = numeric_conversion<int>(strvec[6], 0);

        if (rbus != 0) {
            // TODO(phlpt): Handle the remote-controlled bus case.
        }
        // TODO(phlpt): Get the impedance fields and other data.
    }

    /** function to generate a name for a line based on the input data*/
    std::string generateLineName(const string_viewVector& svec, const std::string& prefix)
    {
        std::string temp = std::string{trim(removeQuotes(svec[1]))};
        std::string temp2;
        if (temp.empty()) {
            temp = std::string{trim(svec[0])};
        }
        if (prefix.empty()) {
            temp2 = temp + "_to_";
        } else {
            temp2 = prefix + '_' + temp + "_to_";
        }

        temp = std::string{trim(removeQuotes(svec[4]))};
        if (temp.empty()) {
            temp = std::string{trim(svec[3])};
        }
        temp2 = temp2 + temp;
        const auto circuitId = trim(svec[7]);
        if (!circuitId.empty() && (circuitId != "1")) {
            temp2.push_back('_');
            temp2.push_back(circuitId[0]);
        }
        return temp2;
    }

    // #branch data[17003]                                ck  se------------long_id_------------st
    // resist
    //  react
    //  charge   rate1  rate2  rate3  rate4 aloss  lngth #ar zone trangi tap_f tap_t  date_in
    //  date_out pid N ty  rate5 rate6  rate7  rate8 ow1 part1 ow2 part2 ow3 part3 ow4 part4 ow5
    //  part5 ow6 part6 ow7 part7 ow8 part8 ohm sdmon
    // #
    void epcReadBranch(CoreObject* parentObject,
                       string_view line,
                       double base,
                       std::vector<GridBus*>& busList,
                       const BasicReaderInfo& bri)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 19) {
            std::cerr << "invalid epc branch record\n";
            return;
        }

        // get the name of the from bus

        auto ind1 = numeric_conversion<int>(strvec[0], 0);

        auto ind2 = numeric_conversion<int>(strvec[3], 0);

        GridBus* bus1 = busList[ind1 - 1];
        GridBus* bus2 = busList[ind2 - 1];

        // check the circuit identifier
        auto name = generateLineName(strvec, bri.prefix);
        auto* lnk = new AcLine(name);
        auto longId = trim(removeQuotes(strvec[8]));
        if (!longId.empty()) {
            lnk->setDescription(std::string{longId});
        }

        // set the base power to that used this model
        lnk->set("basepower", base);
        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);

        addToParentWithRename(lnk, getReaderLinkParent(parentObject, lnk));
        // get the branch parameters
        const int status = toIntSimple(strvec[9]);
        if (status == 0) {
            lnk->disable();
        }

        auto resistance = numeric_conversion<double>(strvec[10], 0.0);
        auto reactance = numeric_conversion<double>(strvec[11], 0.0);

        lnk->set("r", resistance);
        lnk->set("x", reactance);

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance

        // get line capacitance
        auto val = numeric_conversion<double>(strvec[12], 0.0);
        if (val != 0) {
            lnk->set("b", val);
        }
        val = numeric_conversion<double>(strvec[13], 0.0);
        if (val != 0) {
            lnk->set("ratinga", val);
        }
        val = numeric_conversion<double>(strvec[14], 0.0);
        if (val != 0) {
            lnk->set("ratingb", val);
        }
        val = numeric_conversion<double>(strvec[15], 0.0);
        if (val != 0) {
            lnk->set("erating", val);
        }

        val = numeric_conversion<double>(strvec[18], 0.0);
        if (val != 0) {
            lnk->set("length", val, km);
        }
    }

    // #dc line data[0]                                  ck------------long_id_------------st ar
    // zone
    //  resist   react
    //  capac   rate1  rate2  rate3  rate4  len  aloss    date_in date_out PID N  rate5  rate6 rate7
    //  rate8 #len-- - loss - date_in date_out pid N  rate5  rate6  rate7  rate8 ow1 part1 ow2 part2
    //  ow3 part3 ow4 part4 ow5 part5 ow6 part6 ow7 part7 ow8 part8

    void readEpcDcNetwork(CoreObject* parent,
                          const std::vector<GridBus*>& acBuses,
                          const std::vector<std::string>& dcBuses,
                          const std::vector<std::string>& dcLines,
                          const std::vector<std::string>& dcConverters,
                          double base,
                          const BasicReaderInfo& options)
    {
        using Lcc = links::LccDcLine;
        const auto fields = [](string_view record) {
            return splitlineBracket(record,
                                    " :\t",
                                    default_bracket_chars,
                                    delimiter_compression::on);
        };
        struct Station {
            GridBus* mAcBus;
            int mRole;
            int mMode;
            bool mEnabled;
            double mPowerOrder;
            double mVoltageOrder;
            Lcc::Converter mConverter;
        };
        std::unordered_map<int, Station> stations;
        std::unordered_set<int> duplicatedStations;
        for (const auto& record : dcConverters) {
            const auto card = fields(record);
            const auto acNumber = getLineIndex(record);
            if (card.size() < 58 || acNumber < 1 || std::cmp_greater(acNumber, acBuses.size()) ||
                acBuses[acNumber - 1] == nullptr) {
                std::cerr << "Invalid EPC DC converter at AC bus " << acNumber << '\n';
                continue;
            }
            const auto val = [&](size_t index) {
                return numeric_conversion<double>(card[index], 0.0);
            };
            const auto dcNumber = numeric_conversion<int>(card[3], 0);
            const auto role = numeric_conversion<int>(card[9], 0);
            const Station station{.mAcBus = acBuses[acNumber - 1],
                                  .mRole = role,
                                  .mMode = numeric_conversion<int>(card[10], 0),
                                  .mEnabled = val(8) != 0.0,
                                  .mPowerOrder = val(24),
                                  .mVoltageOrder = val(26),
                                  .mConverter = {.bridges = numeric_conversion<int>(card[11], 0),
                                                 .valveBaseKv = val(32),
                                                 .resistanceOhm = val(39),
                                                 .reactanceOhm = val(40),
                                                 .valveDropKv = val(41),
                                                 .tap = val(46),
                                                 .minTap = val(48),
                                                 .maxTap = val(49),
                                                 .tapStep = val(50),
                                                 .minAngleDeg = val(role == 1 ? 34 : 37),
                                                 .nominalMaxAngleDeg = val(role == 1 ? 35 : 38)}};
            if (!stations.emplace(dcNumber, station).second) {
                duplicatedStations.insert(dcNumber);
            }
        }

        std::unordered_map<int, size_t> degree;
        for (const auto& record : dcLines) {
            const auto card = fields(record);
            if (card.size() >= 19) {
                ++degree[numeric_conversion<int>(card[0], 0)];
                ++degree[numeric_conversion<int>(card[3], 0)];
            }
        }

        std::unordered_set<int> busNumbers;
        for (const auto& record : dcBuses) {
            busNumbers.insert(getLineIndex(record));
        }
        std::unordered_set<int> paired;
        std::vector<string_view> nativeLines;
        for (const auto& record : dcLines) {
            const auto card = fields(record);
            if (card.size() < 19) {
                std::cerr << "Invalid EPC DC line record\n";
                continue;
            }
            const auto fromNumber = numeric_conversion<int>(card[0], 0);
            const auto toNumber = numeric_conversion<int>(card[3], 0);
            const auto first = stations.find(fromNumber);
            const auto second = stations.find(toNumber);
            if (!busNumbers.contains(fromNumber) || !busNumbers.contains(toNumber) ||
                first == stations.end() || second == stations.end() || degree[fromNumber] != 1 ||
                degree[toNumber] != 1 || duplicatedStations.contains(fromNumber) ||
                duplicatedStations.contains(toNumber)) {
                nativeLines.push_back(record);
                continue;
            }
            const auto& rectifier = first->second.mRole == 1 ? first->second : second->second;
            const auto& inverter = first->second.mRole == 1 ? second->second : first->second;
            if (rectifier.mRole != 1 || inverter.mRole != 2 || rectifier.mMode != 2 ||
                inverter.mMode != 3 || rectifier.mAcBus == inverter.mAcBus) {
                nativeLines.push_back(record);
                continue;
            }
            const bool enabled =
                rectifier.mEnabled && inverter.mEnabled && numeric_conversion<int>(card[8], 0) != 0;
            const Lcc::Data data{.converters = {rectifier.mConverter, inverter.mConverter},
                                 .control =
                                     enabled ? Lcc::Control::RectifierPower : Lcc::Control::Blocked,
                                 .resistanceOhm = numeric_conversion<double>(card[11], 0.0),
                                 .order = std::abs(rectifier.mPowerOrder),
                                 .scheduledVoltageKv = inverter.mVoltageOrder};
            if (!data.valid()) {
                std::cerr << "EPC LCC " << fromNumber << " to " << toNumber
                          << " blocked: invalid converter or line data\n";
            }
            const auto name =
                "epc_dc_" + std::to_string(fromNumber) + "_" + std::to_string(toNumber);
            auto* link = addLccDcLine(parent,
                                      rectifier.mAcBus,
                                      inverter.mAcBus,
                                      options.prefix.empty() ? name : options.prefix + '_' + name,
                                      data,
                                      base);
            link->setDescription(std::string(trim(removeQuotes(card[1]))) + " to " +
                                 std::string(trim(removeQuotes(card[4]))));
            paired.insert(fromNumber);
            paired.insert(toNumber);
        }

        // Standalone and meshed DC branches retain the existing native DC representation.
        std::vector<DcBus*> nativeBuses;
        for (const auto& record : dcBuses) {
            const auto number = getLineIndex(record);
            if (number < 1 || number >= 100000000 || paired.contains(number)) {
                continue;
            }
            if (std::cmp_greater(number, nativeBuses.size())) {
                nativeBuses.resize(number, nullptr);
            }
            if (nativeBuses[number - 1] == nullptr) {
                auto* bus = new DcBus();
                bus->set("basepower", base);
                epcReadDCBus(bus, record, base, options);
                try {
                    parent->add(bus);
                }
                catch (const ObjectAddFailure&) {
                    addToParentWithRename(bus, parent);
                }
                nativeBuses[number - 1] = bus;
            }
        }
        for (const auto& record : nativeLines) {
            epcReadDCBranch(parent, record, base, nativeBuses, options);
        }
        for (const auto& [number, station] : stations) {
            if (!paired.contains(number)) {
                std::cerr << "Unsupported EPC DC converter topology or mode at DC bus " << number
                          << " (role " << station.mRole << ", mode " << station.mMode << ")\n";
            }
        }
    }

    void epcReadDCBranch(CoreObject* parentObject,
                         string_view line,
                         double base,
                         std::vector<DcBus*>& dcbusList,
                         const BasicReaderInfo& bri)
    {
        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 19) {
            std::cerr << "invalid epc dc branch record\n";
            return;
        }

        // get the name of the from bus

        auto ind1 = numeric_conversion<int>(strvec[0], 0);

        auto ind2 = numeric_conversion<int>(strvec[3], 0);

        if (ind1 < 1 || ind2 < 1 || std::cmp_greater(ind1, dcbusList.size()) ||
            std::cmp_greater(ind2, dcbusList.size()) || dcbusList[ind1 - 1] == nullptr ||
            dcbusList[ind2 - 1] == nullptr) {
            std::cerr << "Invalid DC bus in EPC DC line\n";
            return;
        }
        DcBus* bus1 = dcbusList[ind1 - 1];
        DcBus* bus2 = dcbusList[ind2 - 1];

        // check the circuit identifier
        auto name = generateLineName(strvec, bri.prefix);
        auto* lnk = new links::DcLink(name);
        auto longId = trim(removeQuotes(strvec[7]));
        if (!longId.empty()) {
            lnk->setDescription(std::string{longId});
        }

        // set the base power to that used this model
        lnk->set("basepower", base);
        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);

        addToParentWithRename(lnk, getReaderLinkParent(parentObject, lnk));
        // get the branch parameters
        const int status = toIntSimple(strvec[8]);
        if (status == 0) {
            lnk->disable();
        }

        auto resistance = numeric_conversion<double>(strvec[11], 0.0);
        auto reactance = numeric_conversion<double>(strvec[12], 0.0);

        lnk->set("r", resistance);
        lnk->set("x", reactance);

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance

        // get line capacitance
        // not sure what to do with capacitance
        // double val = numeric_conversion<double>(strvec[13], 0.0);
        // if (val != 0)
        {
            // lnk->set("b", val);
        }
        auto val = numeric_conversion<double>(strvec[14], 0.0);
        if (val != 0) {
            lnk->set("ratinga", val);
        }
        val = numeric_conversion<double>(strvec[15], 0.0);
        if (val != 0) {
            lnk->set("ratingb", val);
        }
        val = numeric_conversion<double>(strvec[16], 0.0);
        if (val != 0) {
            lnk->set("erating", val);
        }

        val = numeric_conversion<double>(strvec[18], 0.0);
        if (val != 0) {
            lnk->set("length", val, km);
        }
    }
    void epcReadTX(CoreObject* parentObject,
                   string_view line,
                   double base,
                   std::vector<GridBus*>& busList,
                   const BasicReaderInfo& bri,
                   const ImpedanceCorrectionTables& correctionTables)
    {
        Link* lnk;
        int code;
        double val;
        int status;
        int cbus;

        auto strvec =
            splitlineBracket(line, " :", default_bracket_chars, delimiter_compression::on);
        if (strvec.size() < 46) {
            std::cerr << "invalid epc transformer record\n";
            return;
        }
        if ((strvec.size() > 81) && (numeric_conversion<int>(strvec[17], 0) != 0)) {
            epcReadThreeWindingTX(parentObject, strvec, base, busList, bri, correctionTables);
            return;
        }
        // get the name of the from bus

        auto ind1 = numeric_conversion<int>(strvec[0], 0);

        auto ind2 = numeric_conversion<int>(strvec[3], 0);

        GridBus* bus1 = busList[ind1 - 1];
        GridBus* bus2 = busList[ind2 - 1];

        // check the circuit identifier

        auto name = generateLineName(strvec, (bri.prefix.empty()) ? "TX_" : (bri.prefix + "_TX_"));
        // Fields after the ':' separator begin with status followed by the
        // transformer type.  Using the status here turns every in-service
        // regulating transformer into a fixed line.
        code = numeric_conversion<int>(strvec[9], 1);
        switch (code) {
            case 0:
            case 1:
            case 11:
                code = 1;
                lnk = new AcLine(name);
                // lnk->set ("type", "transformer");
                break;
            case 2:
            case 12:
                code = 2;
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "voltage");
                break;
            case 3:
            case 13:
                code = 3;
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "mvar");
                break;
            case 4:
            case 14:
                code = 4;
                lnk = new links::AdjustableTransformer(name);
                lnk->set("mode", "mw");
                break;
            default:
                std::cerr << "unrecognized transformer code\n";
                return;
        }
        // set the base power to that used this model
        lnk->set("basepower", base);
        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);

        auto longId = trim(removeQuotes(strvec[7]));
        if (!longId.empty()) {
            lnk->setDescription(std::string{longId});
        }

        addToParentWithRename(lnk, getReaderLinkParent(parentObject, lnk));
        // get the branch parameters
        status = toIntSimple(strvec[8]);
        if (status == 0) {
            lnk->disable();
        }

        auto tbase = numeric_conversion<double>(strvec[22], base);
        if (tbase <= 0.0) {
            tbase = base;
        }
        const auto primaryTerminalKv = numeric_conversion<double>(strvec[2], 0.0);
        const auto secondaryTerminalKv = numeric_conversion<double>(strvec[5], 0.0);
        const auto primaryNominalKv = numeric_conversion<double>(strvec[29], 0.0);
        const auto secondaryNominalKv = numeric_conversion<double>(strvec[30], 0.0);
        const auto primaryVoltageScale = ((primaryTerminalKv > 0.0) && (primaryNominalKv > 0.0)) ?
            primaryNominalKv / primaryTerminalKv :
            1.0;
        const auto secondaryVoltageScale =
            ((secondaryTerminalKv > 0.0) && (secondaryNominalKv > 0.0)) ?
            secondaryNominalKv / secondaryTerminalKv :
            1.0;
        // primary and secondary winding resistance
        auto resistance = numeric_conversion<double>(strvec[23], 0.0);
        auto reactance = numeric_conversion<double>(strvec[24], 0.0);

        // EPC stores the series impedance on the secondary winding's nominal
        // voltage and transformer MVA bases.  Refer it to the connected bus and
        // system bases used by GridDyn.
        const auto impedanceScale = secondaryVoltageScale * secondaryVoltageScale * base / tbase;
        const auto impedanceCorrection =
            correctionFactor(correctionTables,
                             numeric_conversion<int>(strvec[13], 0),
                             numeric_conversion<double>(strvec[32], 0.0));
        lnk->set("r", resistance * impedanceScale * impedanceCorrection);
        lnk->set("x", reactance * impedanceScale * impedanceCorrection);

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance

        // get line capacitance

        val = numeric_conversion<double>(strvec[35], 0.0);
        if (val != 0) {
            lnk->set("ratinga", val);
        }
        val = numeric_conversion<double>(strvec[36], 0.0);
        if (val != 0) {
            lnk->set("ratingb", val);
        }
        val = numeric_conversion<double>(strvec[37], 0.0);
        if (val != 0) {
            lnk->set("erating", val);
        }

        val = numeric_conversion<double>(strvec[45], 0.0);
        if (val != 0) {
            // Convert EPC's winding-voltage ratio to a ratio on the connected
            // buses' per-unit voltage bases.
            lnk->set("tap", val * primaryVoltageScale / secondaryVoltageScale);
        }
        val = numeric_conversion<double>(strvec[32], 0.0);
        if (val != 0) {
            lnk->set("tapangle", val, deg);
        }
        // now get the stuff for the adjustable transformers
        if (code > 1) {
            cbus = numeric_conversion<int>(strvec[10], 0);
            if (cbus != 0) {
                static_cast<links::AdjustableTransformer*>(lnk)->setControlBus(busList[cbus - 1]);
            }
            resistance = numeric_conversion<double>(strvec[40], 0.0);
            reactance = numeric_conversion<double>(strvec[41], 0.0);
            if (code == 4) {
                lnk->set("maxtapangle", resistance, deg);
                lnk->set("mintapangle", reactance, deg);
            } else {
                lnk->set("maxtap", resistance);
                lnk->set("mintap", reactance);
            }
            resistance = numeric_conversion<double>(strvec[42], 0.0);
            reactance = numeric_conversion<double>(strvec[43], 0.0);
            if (code == 4) {
                lnk->set("pmax", resistance, MW);
                lnk->set("pmin", reactance, MW);
            } else if (code == 3) {
                lnk->set("qmax", resistance, MVAR);
                lnk->set("qmin", reactance, MVAR);
            } else {
                lnk->set("vmax", resistance);
                lnk->set("vmin", reactance);
            }
            resistance = numeric_conversion<double>(strvec[44], 0.0);
            if (code == 4) {
                lnk->set("stepsize", resistance, deg);
            } else {
                lnk->set("stepsize", resistance);
            }
        }
    }

}  // namespace
}  // namespace griddyn
