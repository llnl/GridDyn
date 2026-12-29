/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "griddyn/Generator.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
using gmlc::utilities::numeric_conversion;
using gmlc::utilities::stringOps::removeQuotes;
using gmlc::utilities::stringOps::trim;
using units::deg;

namespace {
    GridBus* findPspBus(const std::vector<GridBus*>& busList, std::string_view field)
    {
        const auto number = parseIntegerField<unsigned int>(field);
        return number && number.value < busList.size() ? busList[number.value] : nullptr;
    }

    void pspReadBus(GridBus* bus,
                    const std::string& line,
                    double base,
                    const BasicReaderInfo& readerOptions);
    void pspReadBranch(CoreObject* parentObject,
                       const std::string& line,
                       const std::string& line2,
                       double base,
                       const std::vector<GridBus*>& busList,
                       const BasicReaderInfo& readerOptions);
}  // namespace

/*
The PECO PSAP File Format is fully described in the _PJM Power System
Analysis Package Use's Guide_, available from the Philadelphia
Electric Company. The following is a rough description of the
most important parts of the format.

A PSAP data file is divided into sections by code cards. The code is
in the first three columns. There are something like 60 codes, of
which only four are described in this document.

The 1 code indicates that the next card is the case title. Only one
title is allowed per case.

The 4 card indicates that line data follows. The line data ends with
a 9999 card.

The 5 card indicates that bus data follows. The bus data ends with
a 9999 card.

The 15 card indicates that area interchange data follows. The data ends with
a 9999 card.
*/
void loadPsp(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions)
{
    auto file = openInputFile(fileName);
    std::string line;  // line storage
    std::string line2;  // line 2 storage for transformers
    bool nobus = true;
    std::vector<GridBus*> busList;
    const double base = 100;
    // loop over the sections
    while (std::getline(file, line)) {
        switch (parseIntegerField<int>(std::string_view{line}.substr(0, 3)).valueOr(0)) {
            case 1:
                if (std::getline(file, line) && readerOptions.prefix.empty()) {
                    parentObject->setName(line);
                }
                break;
            case 5: {
                while (std::getline(file, line) && !line.starts_with("9999")) {
                    // Load the buses on the first pass, then rewind for the branch section.
                    if (!nobus || line.size() < 65) {
                        continue;
                    }
                    const auto field = std::string_view{line}.substr(0, 4);
                    const auto number = parseIntegerField<unsigned int>(field);
                    if (!number) {
                        std::cerr << "Invalid PSP bus number '" << field << "'\n";
                        continue;
                    }
                    const auto index = number.value;
                    if (index >= busList.size()) {
                        busList.resize((2 * index) + 1, nullptr);
                    }
                    if (busList[index] != nullptr) {
                        std::cerr << "Invalid bus code " << index << '\n';
                        continue;
                    }
                    auto* bus = new AcBus();
                    pspReadBus(bus, line, base, readerOptions);
                    try {
                        parentObject->add(bus);
                    }
                    catch (const ObjectAddFailure&) {
                        addToParentWithRename(bus, parentObject);
                    }
                    busList[index] = bus;
                }
                if (nobus) {
                    nobus = false;
                    file.clear();
                    file.seekg(0);  // reset the file now
                }
            } break;
            case 4: {
                while (std::getline(file, line) && !line.starts_with("9999")) {
                    if (nobus) {
                        continue;
                    }
                    line2.clear();
                    if (line.size() > 6 && line[6] == 'C' &&
                        (!std::getline(file, line2) || line2.starts_with("9999"))) {
                        break;
                    }
                    pspReadBranch(parentObject, line, line2, base, busList, readerOptions);
                }
            } break;
            case 15: {
                while (std::getline(file, line) && !line.starts_with("9999")) {
                }
            } break;
            default:
                break;
        }
    }
    file.close();
}

/**********************************************************
Read a line from a PSP file corresponding to a bus specification
**********************************************************/

/*
Bus Cards (Code 5 cards)
========================

1-4     Bus number
6       Change code (blank in 5 section)
7       Continue code (blank in 5 section)
8       Regulated bus code:
Blank - load (PQ) bus
1     - gen (PV) bus
2     - swing (V-Theta) bus
10-21   Name
23-26   Bus voltage (control setpoint or solved value).
Three default decimal places.
27-30   Bus angle
31-35   Generation MW
36-40   Generation MVAR (from solution)
41-45   Generation MVAR low limit
46-50   Generation MVAR high limit
51-55   Bus at which generation controls voltage
56-60   GridLoad MW
61-65   GridLoad MVAR
66-70   Shunt MVAR. Reactors are minus.
71-72   GridLoad flow area. (Used for area interchange and losses).

*/

namespace {
    void pspReadBus(GridBus* bus,
                    const std::string& line,
                    double base,
                    const BasicReaderInfo& readerOptions)
    {
        const auto& bri = readerOptions;
        std::string temp;
        GridLoad* load = nullptr;
        Generator* gen = nullptr;
        int code;
        double pValue;
        double qValue;
        double val;
        temp = line.substr(9, 12);
        temp = removeQuotes(temp);
        if (bri.prefix.empty()) {
            if (temp.empty()) {
                temp = line.substr(0, 4);
                gmlc::utilities::stringOps::trimString(temp);
                temp = "BUS_" + temp;
            }
        } else {
            if (temp.empty()) {
                temp = line.substr(0, 4);
                gmlc::utilities::stringOps::trimString(temp);
                temp = bri.prefix + "BUS_" + temp;
            } else {
                temp = bri.prefix + '_' + temp;
            }
        }

        bus->setName(temp);  // set the name

        // get the localBaseVoltage
        temp = line.substr(18, 3);

        val = numeric_conversion<double>(temp, 0.0);

        if (val > 0.0) {
            bus->set("basevoltage", val);
        }
        // voltage and angle common to all bus types
        // get the actual voltage
        temp = line.substr(22, 4);
        val = numeric_conversion<double>(temp, 0.0);
        if (val > 0.0) {
            bus->set("voltage", val / 1000);
        }
        // get the angle
        temp = line.substr(26, 4);
        val = numeric_conversion<double>(temp, 0.0);
        if (val != 0.0) {
            bus->set("angle", val / 180 * kPI);
        }

        // get the bus type
        temp = line.substr(7, 1);
        code = (temp[0] == ' ') ? 0 : numeric_conversion<int>(temp, 0);
        switch (code) {
            case 0:  // PQ
                bus->set("type", "pq");

                break;
            case 1:  // pv bus
                bus->set("type", "pv");
                // get the Qmax and Qmin
                temp = line.substr(40, 5);
                pValue = numeric_conversion<double>(temp, 0.0);
                temp = line.substr(45, 5);
                qValue = numeric_conversion<double>(temp, 0.0);
                if (pValue != 0.0) {
                    bus->set("qmin", pValue / base);
                }
                if (qValue != 0.0) {
                    bus->set("qmax", qValue / base);
                }
                // get the desired voltage
                temp = line.substr(22, 4);
                val = numeric_conversion<double>(temp, 0.0);
                bus->set("vtarget", val / 1000);
                break;
            case 2:  // swing bus
                bus->set("type", "slk");
                // get the desired voltage
                temp = line.substr(22, 4);
                val = numeric_conversion<double>(temp, 0.0);
                bus->set("vtarget", val / 1000);
                temp = line.substr(26, 4);
                val = numeric_conversion<double>(temp, 0.0);
                if (val != 0) {
                    bus->set("atarget", val, deg);
                }
                break;
            default:
                break;
        }
        // load section
        temp = line.substr(55, 5);
        pValue = numeric_conversion<double>(temp, 0.0);
        temp = line.substr(60, 5);
        qValue = numeric_conversion<double>(temp, 0.0);

        if ((pValue != 0) || (qValue != 0)) {
            load = new ZipLoad(pValue / base, qValue / base);
            bus->add(load);
        }
        // get the shunt impedance
        temp = trim(line.substr(65, 5));
        qValue = numeric_conversion<double>(temp, 0.0);
        if (qValue != 0.0) {
            if (load == nullptr) {
                load = new ZipLoad();
                bus->add(load);
            }
            load->set("yq", -qValue / base);
        }
        // get the generation
        temp = trim(line.substr(30, 5));
        pValue = numeric_conversion<double>(temp, 0.0);
        temp = trim(line.substr(35, 5));
        qValue = numeric_conversion<double>(temp, 0.0);

        if ((pValue != 0.0) || (qValue != 0.0)) {
            gen = new Generator();
            bus->add(gen);
            gen->set("p", pValue / base);
            gen->set("q", qValue / base);
            // get the Qmax and Qmin
            temp = line.substr(40, 5);
            pValue = numeric_conversion<double>(temp, 0.0);
            temp = line.substr(45, 5);
            qValue = numeric_conversion<double>(temp, 0.0);
            if (pValue != 0.0) {
                gen->set("qmin", pValue / base);
            }
            if (qValue != 0.0) {
                gen->set("qmax", qValue / base);
            }
        } else if (bus->getType() != GridBus::BusType::PQ) {
            temp = line.substr(40, 5);
            pValue = numeric_conversion<double>(temp, 0.0);
            temp = line.substr(45, 5);
            qValue = numeric_conversion<double>(temp, 0.0);
            if ((pValue != 0.0) || (qValue != 0.0)) {
                gen = new Generator();
                bus->add(gen);
                if (pValue != 0.0) {
                    gen->set("qmin", pValue / base);
                }
                if (qValue != 0.0) {
                    gen->set("qmax", qValue / base);
                }
            }
        }
    }
    /*
    Line Data Card (Code 4 cards)
    =============================

    Cols    Data
    1-4     From bus number
    6       Change code (blank in 4 section)
    7       'C' if second card present for same line. Used for transformers.
    9-12    To bus number
    14      Circuit number (blank in 4 section)
    16      'T' or 'F' - GridLoad flow area of bus at this end of line gets losses.
    18-23   Line resistance in percent of base. (NOT per unit.)
    (percent = 100 x per unit) Two default decimal places.
    24-29   Line reactance, in percent. Two default decimal places.
    30-35   Line charging MVAR (total). Three default decimal places.
    36-40   Transformer tap (per unit turns ratio). Three default decimal
    places, 1000 = 1.000.
    41-45   Min tap, for OLTC. Three default decimal places.
    46-50   Max tap, for OLTC. Three default decimal places.
    51-55   Phase shift angle, for OL phase shifter. Two default decimal places.
    56-60   Remote voltage control bus number. Negative if lower tap increases
    voltage of this bus.
    61-64   Normal MVA rating
    65-68   Emergency MVA rating
    69-72   MVA Base. Default value 100 MVA if blank.

    Second Line Card (follows 'C' in first card)
    ============================================

    1-17    Same as first card, except no 'C'. Can be left blank.
    35-40   Desired MVAR flow or Min voltage setpoint for OLTC.
    41-45   Min phase shifter degrees. Two default decimal places.
    46-50   Max phase shifter degrees. Two default decimal places.
    51-55   Desired MW flow for phase shifter.
    57-60   Controlled line from bus.
    62-65   Controlled line to bus.
    67-70   Available taps (number of taps)
    71-75   Maximum voltage setpoint. Three default decimal places.

    */

    void pspReadBranch(CoreObject* parentObject,
                       const std::string& line,
                       const std::string& line2,
                       double base,
                       const std::vector<GridBus*>& busList,
                       const BasicReaderInfo& readerOptions)
    {
        if (line.size() < 29) {
            return;
        }
        const std::string_view card{line};
        const auto fromField = card.substr(0, 4);
        const auto toField = card.substr(8, 4);
        auto* bus1 = findPspBus(busList, fromField);
        auto* bus2 = findPspBus(busList, toField);
        if (bus1 == nullptr || bus2 == nullptr) {
            std::cerr << "Invalid buses for PSP branch '" << fromField << "' to '" << toField
                      << "'\n";
            return;
        }

        const auto& bri = readerOptions;
        Link* lnk;
        double val;
        const bool istransformer = line[6] == 'C';
        auto name = std::string{fromField} + "_to_";
        name.append(toField);
        if (!bri.prefix.empty()) {
            name = bri.prefix + '_' + name;
        }

        const auto taps = istransformer && line2.size() > 66 ?
            parseIntegerField<unsigned int>(std::string_view{line2}.substr(66, 4)) :
            NumericParseResult<unsigned int>{.error = NumericParseError::EMPTY};
        if (taps) {
            lnk = new links::AdjustableTransformer();
            lnk->set("nsteps", static_cast<double>(taps.value));
            /*TODO add the controls for an adjustable transformer*/
        } else {
            lnk = new AcLine();
        }
        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);
        // get the circuit number
        if (line[13] != ' ') {
            if (line[13] != '1') {
                name.push_back('_');
                name.push_back(line[13]);
            }
        }
        lnk->setName(name);
        addToParentWithRename(lnk, parentObject);

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance
        auto temp = line.substr(17, 6);
        const auto resistance = numeric_conversion<double>(temp, 0.0);
        temp = line.substr(23, 6);
        const auto reactance = numeric_conversion<double>(temp, 0.0);

        lnk->set("r", resistance / 100.0);
        lnk->set("x", reactance / 100.0);
        // get line capacitance
        temp = line.substr(29, 6);
        val = numeric_conversion<double>(temp, 0.0);
        lnk->set("b", val / base);

        // turns ratio
        if (istransformer && line.size() >= 35) {
            temp = line.substr(35, 5);
            val = numeric_conversion<double>(temp, 0.0);
            if (val > 0.0) {
                lnk->set("tap", val / 1000.0);
            }
            // tapAngle
            val = line.size() >= 50 ? numeric_conversion(trim(line.substr(50, 5)), 0.0) : 0.0;
            if (val != 0.0) {
                lnk->set("tapangle", val / 1000.0);
            }
        }
    }
}  // namespace

}  // namespace griddyn
