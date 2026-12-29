/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/string_viewConversion.h"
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
using units::MW;

static void cdfReadBusLine(GridBus* bus,
                           const std::string& line,
                           double base,
                           const BasicReaderInfo& readerOptions);
static void cdfReadBranch(CoreObject* parentObject,
                          const std::string& line,
                          double base,
                          const std::vector<GridBus*>& busList,
                          const BasicReaderInfo& readerOptions);

static NumericParseResult<unsigned int> cdfBusNumber(std::string_view field)
{
    field = gmlc::utilities::string_viewOps::trim(field);
    if (field.starts_with('+')) {
        field.remove_prefix(1);
    }
    return parseIntegerToken<unsigned int>(field);
}

static GridBus* findCdfBus(const std::vector<GridBus*>& busList, unsigned int number)
{
    return number < busList.size() ? busList[number] : nullptr;
}

void loadCdf(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions)
{
    auto file = openInputFile(fileName);
    std::string line;  // line storage
    std::string temp1;  // temporary storage for substrings

    std::vector<GridBus*> busList;
    double base = 100;

    /* Process the first line
    First card in file.

  Columns  2- 9   Date, in format DD/MM/YY with leading zeros. If no date
            provided, use 0b/0b/0b where b is blank.
  Columns 11-30   Originator's name (A)
  Columns 32-37   MVA Base (F*)
  Columns 39-42   Year (I)
  Column  44      Season (S - Summer, W - Winter)
  Column  46-73   Case identification (A) */

    if (std::getline(file, line)) {
        while (line.size() < 36) {
            if (!(std::getline(file, line))) {
                return;
            }
        }
        // std::cout<<line<<'\n';

        temp1 = line.substr(31, 5);  // get the base power
        base = gmlc::utilities::numConv<double>(
            gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(31, 5)));
        parentObject->set("basepower", base);
        temp1 = line.substr(45, 27);
        gmlc::utilities::stringOps::trimString(temp1);
        if (readerOptions.prefix.empty()) {
            parentObject->setName(temp1);
        }
    }
    // loop over the sections
    while (std::getline(file, line)) {
        if (line.starts_with("BUS")) {
            bool morebus = true;
            while (morebus) {
                if (std::getline(file, line)) {
                    temp1 = line.substr(0, 4);
                    if (temp1 == "-999") {
                        morebus = false;
                        continue;
                    }
                    if (line.size() <= 114) {
                        continue;
                    }
                    const auto number = cdfBusNumber(temp1);
                    if (!number) {
                        std::cerr << "Invalid CDF bus number '" << temp1 << "'\n";
                        continue;
                    }
                    const auto index = number.value;
                    if (index >= busList.size()) {
                        busList.resize((2 * index) + 1, nullptr);
                    }
                    if (busList[index] == nullptr) {
                        busList[index] = new AcBus();
                        busList[index]->set("basepower", base);  // set the basepower for the bus
                        busList[index]->setUserID(index);
                        cdfReadBusLine(busList[index], line, base, readerOptions);
                        try {
                            parentObject->add(busList[index]);
                        }
                        catch (const ObjectAddFailure&) {
                            addToParentWithRename(busList[index], parentObject);
                        }
                    } else {
                        std::cerr << "Invalid bus code " << index << '\n';
                    }
                } else {
                    morebus = false;
                }
            }
        } else if (line.starts_with("BRANCH")) {
            bool morebranch = true;
            while (morebranch) {
                if (std::getline(file, line)) {
                    temp1 = line.substr(0, 4);
                    if (temp1 == "-999") {
                        morebranch = false;
                        continue;
                    }
                    if (temp1.length() < 4) {
                        continue;
                    }
                    cdfReadBranch(parentObject, line, base, busList, readerOptions);
                } else {
                    morebranch = false;
                }
            }
        }
    }
    file.close();
}

/**********************************************************
Read a line from a CDF file corresponding to a bus specification
**********************************************************/

/*
Columns  1- 4   Bus number (I) *
Columns  7-17   Name (A) (left justify) *
Columns 19-20   GridLoad flow area number (I) Don't use zero! *
Columns 21-23   Loss zone number (I)
Columns 25-26   Type (I) *
0 - Unregulated (load, PQ)
1 - Hold MVAR generation within voltage limits, (PQ)
2 - Hold voltage within VAR limits (gen, PV)
3 - Hold voltage and angle (swing, V-Theta) (must always
have one)
Columns 28-33   Final voltage, pu (F) *
Columns 34-40   Final angle, degrees (F) *
Columns 41-49   GridLoad MW (F) *
Columns 50-58   GridLoad MVAR (F) *
Columns 59-67   Generation MW (F) *
Columns 68-75   Generation MVAR (F) *
Columns 77-83   Base KV (F)
Columns 85-90   Desired volts (pu) (F) (This is desired remote voltage if
this bus is controlling another bus.
Columns 91-98   Maximum MVAR or voltage limit (F)
Columns 99-106  Minimum MVAR or voltage limit (F)
Columns 107-114 Shunt conductance G (per unit) (F) *
Columns 115-122 Shunt susceptance B (per unit) (F) *
Columns 124-127 Remote controlled bus number
*/

static void cdfReadBusLine(GridBus* bus,
                           const std::string& line,
                           double base,
                           const BasicReaderInfo& readerOptions)
{
    const auto& bri = readerOptions;
    ZipLoad* load = nullptr;
    Generator* gen = nullptr;

    std::string temp = trim(line.substr(5, 12));
    std::string temp2 = (temp.length() >= 11) ? trim(temp.substr(9, 3)) : "";

    temp = removeQuotes(temp);
    temp = trim(temp);
    if (!(bri.prefix.empty())) {
        if (temp.empty()) {
            temp = bri.prefix + "_BUS_" + std::to_string(bus->getUserID());
        } else {
            temp = bri.prefix + '_' + temp;
        }
    } else if (temp.empty()) {
        temp = "BUS_" + std::to_string(bus->getUserID());
    }

    bus->setName(temp);  // set the name
    // skip the load flow area and loss zone for now
    // get the localBaseVoltage
    temp = line.substr(76, 6);
    double val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(76, 6)));
    if (val > 0.0) {
        bus->set("basevoltage", val);
    } else if (!temp2.empty()) {
        val = numeric_conversion(temp2, 0.0);
        if (val > 0) {
            bus->set("basevoltage", val);
        } else {
            val = convertBV(temp2);
            if (val > 0) {
                bus->set("basevoltage", val);
            }
        }
    }
    // voltage and angle common to all bus types
    // get the actual voltage
    temp = line.substr(27, 6);
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(27, 6)));
    bus->set("voltage", val);
    // get the angle
    temp = line.substr(33, 7);
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(33, 7)));
    bus->set("angle", val / 180 * kPI);

    // get the bus type
    temp = line.substr(24, 2);
    double realPower{0.0};
    double reactivePower{0.0};
    const int code = gmlc::utilities::numConv<int>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(24, 2)));
    switch (code) {
        case 0:  // PQ
            bus->set("type", "pq");
            break;
        case 1:  // PQ Voltage limits
            bus->set("type", "pq");
            // get the Vmax and Vmin
            temp = line.substr(90, 7);
            realPower = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(90, 7)));
            temp = line.substr(98, 7);
            reactivePower = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(98, 7)));
            bus->set("vmax", realPower);
            bus->set("vmin", reactivePower);
            // get the desired voltage
            temp = line.substr(27, 6);
            val = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(27, 6)));
            bus->set("voltage", val);
            break;
        case 2:  // pv bus
            bus->set("type", "pv");
            // get the Qmax and Qmin
            temp = line.substr(90, 7);
            realPower = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(90, 7)));
            temp = line.substr(98, 7);
            reactivePower = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(98, 7)));
            if (realPower > 0) {
                bus->set("qmax", realPower / base);
            }
            if (reactivePower < 0) {
                bus->set("qmin", reactivePower / base);
            }
            // get the desired voltage
            temp = line.substr(84, 6);
            val = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(84, 6)));
            bus->set("vtarget", val);
            break;
        case 3:  // swing bus
            bus->set("type", "slk");
            // get the desired voltage
            temp = line.substr(84, 6);
            val = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(84, 6)));
            bus->set("vtarget", val);
            temp = line.substr(33, 7);
            val = gmlc::utilities::numConv<double>(
                gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(33, 7)));
            bus->set("atarget", val, deg);
            break;
        default:
            bus->set("type", "pq");
            break;
    }
    temp = line.substr(40, 9);
    realPower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(40, 9)));
    temp = line.substr(49, 9);
    reactivePower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(49, 9)));

    if ((realPower != 0) || (reactivePower != 0)) {
        load = new ZipLoad(realPower / base, reactivePower / base);
        bus->add(load);
    }
    // get the shunt impedance
    realPower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(106, 8)));
    reactivePower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(114, 8)));
    if ((realPower != 0) || (reactivePower != 0)) {
        if (load == nullptr) {
            load = new ZipLoad();
            bus->add(load);
        }
        if (realPower != 0) {
            load->set("yp", realPower);
        }
        if (reactivePower != 0) {
            load->set("yq", -reactivePower);
        }
    }
    // get the generation
    realPower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(58, 9)));
    reactivePower = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(67, 8)));

    if ((realPower != 0) || (reactivePower != 0) || (code == 3)) {
        gen = new Generator();
        bus->add(gen);
        gen->set("p", realPower / base);
        gen->set("q", reactivePower / base);
        // get the Qmax and Qmin
        temp = line.substr(90, 7);
        realPower = gmlc::utilities::numConv<double>(
            gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(90, 7)));
        temp = line.substr(98, 7);
        reactivePower = gmlc::utilities::numConv<double>(
            gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(98, 7)));
        if (realPower != 0) {
            gen->set("qmax", realPower / base);
        }
        if (reactivePower != 0) {
            gen->set("qmin", reactivePower / base);
        }
    } else if (bus->getType() != GridBus::BusType::PQ) {
        temp = line.substr(90, 7);
        realPower = gmlc::utilities::numConv<double>(
            gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(90, 7)));
        temp = line.substr(98, 7);
        reactivePower = gmlc::utilities::numConv<double>(
            gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(98, 7)));
        if ((realPower != 0) || (reactivePower != 0)) {
            gen = new Generator();
            bus->add(gen);
            if (realPower != 0) {
                gen->set("qmax", realPower / base);
            }
            if (reactivePower != 0) {
                gen->set("qmin", reactivePower / base);
            }
        }
    }
}
/*
Columns  1- 4   Tap bus number (I) *
                 For transformers or phase shifters, the side of the model
                 the non-unity tap is on
Columns  6- 9   Z bus number (I) *
                 For transformers and phase shifters, the side of the model
                 the device impedance is on.
Columns 11-12   GridLoad flow area (I)
Columns 14-15   Loss zone (I)
Column  17      Circuit (I) * (Use 1 for single lines)
Column  19      Type (I) *
                 0 - Transmission line
                 1 - Fixed tap
                 2 - Variable tap for voltage control (TCUL, LTC)
                 3 - Variable tap (turns ratio) for MVAR control
                 4 - Variable phase angle for MW control (phase shifter)
Columns 20-29   Branch resistance R, per unit (F) *
Columns 30-39   Branch reactance X, per unit (F) * No zero impedance lines
Columns 40-50   Line charging B, per unit (F) * (total line charging, +B)
Columns 51-55   Line MVA rating No 1 (I) Left justify!
Columns 57-61   Line MVA rating No 2 (I) Left justify!
Columns 63-67   Line MVA rating No 3 (I) Left justify!
Columns 69-72   Control bus number
Column  74      Side (I)
                 0 - Controlled bus is one of the terminals
                 1 - Controlled bus is near the tap side
                 2 - Controlled bus is near the impedance side (Z bus)
Columns 77-82   Transformer final turns ratio (F)
Columns 84-90   Transformer (phase shifter) final angle (F)
Columns 91-97   Minimum tap or phase shift (F)
Columns 98-104  Maximum tap or phase shift (F)
Columns 106-111 Step size (F)
Columns 113-119 Minimum voltage, MVAR or MW limit (F)
Columns 120-126 Maximum voltage, MVAR or MW limit (F)
*/

static void cdfReadBranch(CoreObject* parentObject,
                          const std::string& line,
                          double base,
                          const std::vector<GridBus*>& busList,
                          const BasicReaderInfo& readerOptions)
{
    if (line.size() <= 105) {
        std::cerr << "Incomplete CDF branch record\n";
        return;
    }
    const std::string_view card{line};
    const auto fromField = card.substr(0, 4);
    const auto toField = card.substr(5, 4);
    const auto fromNumber = cdfBusNumber(fromField);
    const auto toNumber = cdfBusNumber(toField);
    auto* bus1 = fromNumber ? findCdfBus(busList, fromNumber.value) : nullptr;
    auto* bus2 = toNumber ? findCdfBus(busList, toNumber.value) : nullptr;
    if (bus1 == nullptr || bus2 == nullptr) {
        std::cerr << "Invalid buses for CDF branch '" << fromField << "' to '" << toField << "'\n";
        return;
    }

    const auto& bri = readerOptions;
    Link* lnk = nullptr;
    double resistance;
    double reactance;
    double val;
    std::string name = trim(line.substr(0, 4)) + "_to_" + trim(line.substr(5, 4));
    if (!bri.prefix.empty()) {
        name = bri.prefix + '_' + name;
    }

    if (line[16] != '1')  // check if there is a circuit indicator
    {
        name.push_back('_');
        name.push_back(line[16]);
    }
    // get the branch type
    const int code = numeric_conversion<int>(line.substr(18, 1), 0);
    if (code >= 2 && code <= 4 && line.size() < 119) {
        std::cerr << "Incomplete CDF transformer record\n";
        return;
    }
    switch (code) {
        case 0:  // ac line
        case 1:  // transformer
            lnk = new AcLine();
            lnk->set("basepower", base);
            break;
        case 2: {
            auto* transformer = new links::AdjustableTransformer();
            lnk = transformer;
            lnk->set("mode", "voltage");
            lnk->set("basepower", base);
            const auto cbus = numeric_conversion<int>(line.substr(68, 4), 0);
            if (cbus > 0) {
                if (auto* controlBus = findCdfBus(busList, static_cast<unsigned int>(cbus))) {
                    transformer->setControlBus(controlBus);
                }
            }
            const auto temp = line.substr(73, 1);
            if (temp[0] != ' ') {
                auto cntrl = numeric_conversion<int>(temp, 0);
                if (cntrl != 0) {
                    if (cntrl == 1) {
                        lnk->set("direction", -1);
                    } else {
                        lnk->set("direction", 1);
                    }
                }
            }

            // get Vmin and Vmax
            resistance = numeric_conversion(line.substr(112, 7), 0.0);
            reactance = numeric_conversion(line.substr(119, 7), 0.0);

            lnk->set("vmin", resistance);
            lnk->set("vmax", reactance);
            // get tapMin and tapMax
            resistance = numeric_conversion(line.substr(90, 7), 0.0);
            reactance = numeric_conversion(line.substr(97, 7), 0.0);
            lnk->set("mintap", resistance);
            lnk->set("maxtap", reactance);
            break;
        }
        case 3:
            lnk = new links::AdjustableTransformer();
            lnk->set("basepower", base);
            lnk->set("mode", "mvar");
            resistance = numeric_conversion(line.substr(112, 7), 0.0);
            reactance = numeric_conversion(line.substr(119, 7), 0.0);
            lnk->set("qmin", resistance, MW);
            lnk->set("qmax", reactance, MW);
            // get tapMin and tapMax
            resistance = numeric_conversion(line.substr(90, 7), 0.0);
            reactance = numeric_conversion(line.substr(97, 7), 0.0);
            lnk->set("mintap", resistance);
            lnk->set("maxtap", reactance);
            break;
        case 4:
            lnk = new links::AdjustableTransformer();
            lnk->set("basepower", base);
            lnk->set("mode", "mw");
            resistance = numeric_conversion(line.substr(112, 7), 0.0);
            reactance = numeric_conversion(line.substr(119, 7), 0.0);
            lnk->set("pmin", resistance, MW);
            lnk->set("pmax", reactance, MW);
            // get tapAngleMin and tapAngleMax
            resistance = numeric_conversion(line.substr(90, 7), 0.0);
            reactance = numeric_conversion(line.substr(97, 7), 0.0);
            lnk->set("mintapangle", resistance, deg);
            lnk->set("maxtapangle", reactance, deg);
            break;
        default:
            std::cout << "unrecognized line code " << std::to_string(code) << '\n';
            return;
    }

    lnk->updateBus(bus1, 1);
    lnk->updateBus(bus2, 2);
    lnk->setName(name);
    addToParentWithRename(lnk, parentObject);

    // skip the load flow area and loss zone and circuit for now TODO:: PT Fix this when area
    // controls are put in place

    // get the branch impedance
    resistance = numeric_conversion(line.substr(19, 10), 0.0);
    reactance = numeric_conversion(line.substr(29, 10), 0.0);

    lnk->set("r", resistance);
    lnk->set("x", reactance);
    // get line capacitance
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(40, 11)));
    lnk->set("b", val);

    // turns ratio
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(76, 6)));
    if (val > 0) {
        lnk->set("tap", val);
    }
    // tapStepSize
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(105, 6)));
    if (val != 0) {
        if (code == 4) {
            lnk->set("tapchange", val * kPI / 180.0);
        } else if (code >= 2) {
            lnk->set("tapchange", val);
        }
    }

    // tapAngle
    val = gmlc::utilities::numConv<double>(
        gmlc::utilities::string_viewOps::trim(std::string_view{line}.substr(83, 7)));
    if (val != 0) {
        lnk->set("tapangle", val, deg);
    }
}

double convertBV(std::string& baseVoltageCode)
{
    double val = 0.0;
    gmlc::utilities::stringOps::trimString(baseVoltageCode);
    if ((baseVoltageCode == "V1") || (baseVoltageCode == "HV")) {
        val = 345;
    } else if ((baseVoltageCode == "V2") || (baseVoltageCode == "LV")) {
        val = 138;
    } else if ((baseVoltageCode == "ZV") || (baseVoltageCode == "V7")) {
        val = 1;
    } else if ((baseVoltageCode == "TV") || (baseVoltageCode == "V4")) {
        val = 33;
    } else if (baseVoltageCode == "V3") {
        val = 161;
    } else if (baseVoltageCode == "V5") {
        val = 14;
    } else if (baseVoltageCode == "V6") {
        val = 11;
    }
    return val;
}

}  // namespace griddyn
