/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/ObjectFactoryTemplates.hpp"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "griddyn/Generator.h"
#include "griddyn/GridBus.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/loads/ZipLoad.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>

namespace griddyn {
using gmlc::utilities::numeric_conversion;
using gmlc::utilities::stringOps::removeQuotes;
using gmlc::utilities::stringOps::trim;
using units::MVAR;
using units::MW;
namespace {
    using PtiBusMap = std::unordered_map<index_t, GridBus*>;
    constexpr index_t busNumberLimit = 100000000;

    int readPtiInteger(const std::string& field)
    {
        const auto integer = parseIntegerField<int>(field);
        return integer ? integer.value : std::stoi(field);
    }

    bool nextPtiRecord(std::ifstream& file, std::string& line)
    {
        while (std::getline(file, line)) {
            const std::string_view card{line};
            if (card.find_first_not_of(" \t\r\n") == std::string_view::npos) {
                continue;
            }
            const auto field = card.substr(0, card.find_first_of(",;/"));
            const auto number = parseIntegerField<index_t>(field);
            // The zero card ends the section. Leading zeros on a bus number are padding.
            return !number || number.value != 0;
        }
        return false;
    }

    GridBus* findPtiBus(const PtiBusMap& busesByNumber, std::string_view field)
    {
        const auto number = parseIntegerField<index_t>(field);
        if (!number) {
            return nullptr;
        }
        const auto bus = busesByNumber.find(number.value);
        return bus == busesByNumber.end() ? nullptr : bus->second;
    }

    void ptiReadBus(GridBus* bus, const stringVec& strvec, const BasicReaderInfo& opt);
    void ptiReadLoad(GridLoad* load, const stringVec& strvec);
    void ptiReadFixedShunt(GridLoad* load, const stringVec& strvec);
    void ptiReadGen(Generator* gen, const stringVec& strvec);
    void ptiReadBranch(CoreObject* parentObject,
                       const std::string& line,
                       const PtiBusMap& busesByNumber,
                       const BasicReaderInfo& opt);
    void ptiReadTX(CoreObject* parentObject,
                   const stringVec& fields,
                   const std::string& impedance,
                   const std::string& winding,
                   const PtiBusMap& busesByNumber,
                   const BasicReaderInfo& opt);
}  // namespace

// static variables with the factories
// get the basic busFactory
static TypeFactory<GridBus>* gBusfactory = nullptr;

// get the basic load Factory
static TypeFactory<GridLoad>* gLdfactory = nullptr;
// get the basic Link Factory
static TypeFactory<Link>* gLinkfactory = nullptr;
// get the basic Generator Factory
static TypeFactory<Generator>* gGenfactory = nullptr;

void loadPti(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& readerOptions)
{
    auto file = openInputFile(fileName);
    std::string line;  // line storage
    PtiBusMap busesByNumber;
    BasicReaderInfo opt(readerOptions);

    /*load up the factories*/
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
    // The case header precedes two title cards and the bus data.
    if (std::getline(file, line)) {
        const auto headerFields = gmlc::utilities::stringOps::splitline(line);
        if (headerFields.size() > 1) {
            opt.base = numeric_conversion<double>(headerFields[1], opt.base);
            parentObject->set("basepower", opt.base);
        }
        if (headerFields.size() > 5) {
            opt.basefreq = numeric_conversion<double>(headerFields[5], opt.basefreq);
        }
    }
    if (std::getline(file, line)) {
        parentObject->setName(trim(line.substr(0, line.find(','))));
    }
    // get the second comment line and ignore it
    std::getline(file, line);
    while (nextPtiRecord(file, line)) {
        const auto fields = gmlc::utilities::stringOps::splitline(line);
        if (fields.size() < 9) {
            std::cerr << "Incomplete PTI bus record: " << line << '\n';
            continue;
        }
        const auto number = parseIntegerField<index_t>(fields.front());
        if (!number || number.value <= 0 || number.value >= busNumberLimit) {
            std::cerr << "Invalid PTI bus number '" << fields.front() << "'\n";
            continue;
        }
        const auto index = number.value;
        if (busesByNumber.contains(index)) {
            std::cerr << "Invalid bus code " << index << '\n';
            continue;
        }
        auto* bus = gBusfactory->makeTypeObject();
        bus->setUserID(index);
        ptiReadBus(bus, fields, opt);
        try {
            parentObject->add(bus);
        }
        catch (const ObjectAddFailure&) {
            addToParentWithRename(bus, parentObject);
        }
        busesByNumber.emplace(index, bus);
    }

    const auto readBusDevices =
        [&](auto* factory, auto readDevice, std::size_t requiredFields, const char* deviceType) {
            while (nextPtiRecord(file, line)) {
                const auto fields = gmlc::utilities::stringOps::splitline(line);
                auto* bus = fields.size() >= requiredFields ?
                    findPtiBus(busesByNumber, fields.front()) :
                    nullptr;
                if (bus == nullptr) {
                    std::cerr << "Invalid bus or incomplete PTI " << deviceType
                              << " record: " << line << '\n';
                    continue;
                }
                auto* device = factory->makeTypeObject();
                bus->add(device);
                readDevice(device, fields);
            }
        };
    readBusDevices(gLdfactory, ptiReadLoad, 11, "load");
    readBusDevices(gLdfactory, ptiReadFixedShunt, 5, "fixed shunt");
    readBusDevices(gGenfactory, ptiReadGen, 15, "generator");

    while (nextPtiRecord(file, line)) {
        ptiReadBranch(parentObject, line, busesByNumber, opt);
    }

    std::string impedance;
    std::string winding;
    std::string remainingWinding;
    while (nextPtiRecord(file, line)) {
        const auto fields = gmlc::utilities::stringOps::splitline(line);
        if (fields.size() < 3) {
            std::cerr << "Incomplete PTI transformer header: " << line << '\n';
            break;
        }
        int tertiaryBus;
        try {
            // The legacy third-winding field determines the number of cards to consume.
            tertiaryBus = readPtiInteger(fields[2]);
        }
        catch (const std::logic_error&) {
            std::cerr << "Invalid third bus number in PTI transformer header: " << line << '\n';
            break;
        }
        if (!std::getline(file, impedance) || !std::getline(file, winding) ||
            !std::getline(file, remainingWinding) ||
            (tertiaryBus != 0 && !std::getline(file, remainingWinding))) {
            std::cerr << "Incomplete PTI transformer record: " << line << '\n';
            break;
        }
        if (tertiaryBus != 0) {
            std::cout << "3 winding transformers not supported at this time\n";
            continue;
        }
        ptiReadTX(parentObject, fields, impedance, winding, busesByNumber, opt);
    }
    file.close();
}

namespace {

    void ptiReadBus(GridBus* bus, const stringVec& strvec, const BasicReaderInfo& opt)
    {
        std::string temp;
        std::string temp2;
        double baseVoltage;
        double voltageMagnitude;
        double voltageAngle;
        int type;

        // get the bus name
        temp = strvec[0];
        gmlc::utilities::stringOps::trimString(temp);
        temp2 = strvec[1];
        // check for quotes on the name
        removeQuotes(temp2);
        if (opt.prefix.empty()) {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = "BUS_" + temp;
            }
        } else {
            if (temp2.empty())  // 12 spaces is default value which would all get trimmed
            {
                temp2 = opt.prefix + '_' + temp;
            } else {
                temp2 = opt.prefix + '_' + temp2;
            }
        }
        bus->setName(temp2);

        // get the localBaseVoltage
        const auto parsedBaseVoltage = parseRealToken(strvec[2]);
        baseVoltage = parsedBaseVoltage ? parsedBaseVoltage.value : std::stod(strvec[2]);
        if (baseVoltage > 0.0) {
            bus->set("basevoltage", baseVoltage);
        }

        // get the bus type
        if (strvec[3].empty()) {
            type = 1;
        } else {
            type = readPtiInteger(strvec[3]);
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
                temp = "PQ";
                break;
        }
        bus->set("type", temp);
        // skip the load flow area and loss zone for now
        // skip the owner information
        // get the voltage and angle specifications
        voltageMagnitude = numeric_conversion<double>(strvec[7], 0.0);
        voltageAngle = numeric_conversion<double>(strvec[8], 0.0);
        if (voltageAngle != 0) {
            bus->set("angle", voltageAngle / 180 * kPI);
        }
        if (voltageMagnitude != 0) {
            bus->set("voltage", voltageMagnitude);
        }
    }

    void ptiReadLoad(GridLoad* load, const stringVec& strvec)
    {
        std::string temp;
        std::string prefix;
        double pValue;
        double qValue;
        int status;

        // get the load index and name
        temp = strvec[1];
        gmlc::utilities::stringOps::trimString(temp);
        prefix = load->getParent()->getName() + "_load_" + temp;
        load->setName(prefix);

        // get the status
        status = readPtiInteger(strvec[2]);
        if (status == 0) {
            load->disable();
        }
        // skip the area and zone information for now

        // get the constant power part of the load
        pValue = numeric_conversion<double>(strvec[5], 0.0);
        qValue = numeric_conversion<double>(strvec[6], 0.0);
        if (pValue != 0.0) {
            load->set("p", pValue, MW);
        }
        if (qValue != 0.0) {
            load->set("q", qValue, MVAR);
        }
        // get the constant current part of the load
        pValue = numeric_conversion<double>(strvec[7], 0.0);
        qValue = numeric_conversion<double>(strvec[8], 0.0);
        if (pValue != 0.0) {
            load->set("ip", pValue, MW);
        }
        if (qValue != 0.0) {
            load->set("iq", qValue, MVAR);
        }
        // get the impedance part of the load
        // note:: in PU power units, need to convert to Pu resistance
        pValue = numeric_conversion<double>(strvec[9], 0.0);
        qValue = numeric_conversion<double>(strvec[10], 0.0);
        if (pValue != 0.0) {
            load->set("r", pValue, MW);
        }
        if (qValue != 0.0) {
            load->set("x", qValue, MVAR);
        }
        // ignore the owner field
    }

    void ptiReadFixedShunt(GridLoad* load, const stringVec& strvec)
    {
        std::string temp;
        std::string prefix;
        double pValue;
        double qValue;
        int status;

        // get the load index and name
        temp = strvec[1];
        gmlc::utilities::stringOps::trimString(temp);
        prefix = load->getParent()->getName() + "_shunt_" + temp;
        load->setName(prefix);

        // get the status
        status = readPtiInteger(strvec[2]);
        if (status == 0) {
            load->disable();
        }
        // skip the area and zone information for now

        // get the constant power part of the load
        pValue = numeric_conversion<double>(strvec[3], 0.0);
        qValue = numeric_conversion<double>(strvec[4], 0.0);
        if (pValue != 0.0) {
            load->set("yp", pValue, MW);
        }
        if (qValue != 0.0) {
            load->set("yq", -qValue, MVAR);
        }
    }

    void ptiReadGen(Generator* gen, const stringVec& strvec)
    {
        // get the load index and name
        const std::string temp = trim(strvec[1]);
        const std::string prefix = gen->getParent()->getName() + "_Gen_" + temp;
        gen->setName(prefix);
        // get the status
        auto status = readPtiInteger(strvec[14]);
        if (status == 0) {
            gen->disable();
        }

        // get the power generation
        auto pValue = numeric_conversion<double>(strvec[2], 0.0);
        auto qValue = numeric_conversion<double>(strvec[3], 0.0);
        if (pValue != 0.0) {
            gen->set("p", pValue, MW);
        }
        if (qValue != 0.0) {
            gen->set("q", qValue, MVAR);
        }
        // get the Qmax and Qmin
        pValue = numeric_conversion<double>(strvec[4], 0.0);
        qValue = numeric_conversion<double>(strvec[5], 0.0);
        if (pValue != 0.0) {
            gen->set("qmax", pValue, MW);
        }
        if (qValue != 0.0) {
            gen->set("qmin", qValue, MVAR);
        }
        auto voltage = numeric_conversion<double>(strvec[6], 0.0);
        if (voltage > 0) {
            gen->set("vtarget", voltage);
        }
        // TODO(phlpt): Handle the remote-controlled bus case.
        // TODO(phlpt): Get the impedance fields and other data.
    }

    void ptiReadBranch(CoreObject* parentObject,
                       const std::string& line,
                       const PtiBusMap& busesByNumber,
                       const BasicReaderInfo& opt)
    {
        const auto strvec = gmlc::utilities::stringOps::splitline(line);
        if (strvec.size() < 14) {
            std::cerr << "Incomplete PTI branch record: " << line << '\n';
            return;
        }
        auto* bus1 = findPtiBus(busesByNumber, strvec[0]);
        auto* bus2 = findPtiBus(busesByNumber, strvec[1]);
        if (bus1 == nullptr || bus2 == nullptr) {
            std::cerr << "Invalid buses for PTI branch: " << strvec[0] << ", " << strvec[1] << '\n';
            return;
        }
        auto name = strvec[0] + "_to_" + strvec[1];
        if (!opt.prefix.empty()) {
            name = opt.prefix + '_' + name;
        }
        auto* lnk = gLinkfactory->makeTypeObject();
        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);
        lnk->setName(name);

        parentObject->add(lnk);

        const auto status = readPtiInteger(strvec[13]);
        if (status == 0) {
            lnk->disable();
        }

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance

        const auto resistance = numeric_conversion<double>(strvec[3], 0.0);
        const auto reactance = numeric_conversion<double>(strvec[4], 0.0);

        lnk->set("r", resistance);
        lnk->set("x", reactance);
        // get line capacitance
        const auto val = numeric_conversion<double>(strvec[5], 0.0);
        lnk->set("b", val);

        // TODO(phlpt): Get the other parameters; not critical for power flow.
    }

    void ptiReadTX(CoreObject* parentObject,
                   const stringVec& strvec,
                   const std::string& impedance,
                   const std::string& winding,
                   const PtiBusMap& busesByNumber,
                   const BasicReaderInfo& opt)
    {
        const auto strvec2 = gmlc::utilities::stringOps::splitline(impedance);
        const auto strvec3 = gmlc::utilities::stringOps::splitline(winding);
        if (strvec.size() < 12 || strvec2.size() < 2 || strvec3.size() < 7) {
            std::cerr << "Incomplete PTI two-winding transformer record\n";
            return;
        }
        auto* bus1 = findPtiBus(busesByNumber, strvec[0]);
        auto* bus2 = findPtiBus(busesByNumber, strvec[1]);
        if (bus1 == nullptr || bus2 == nullptr) {
            std::cerr << "Invalid buses for PTI transformer: " << strvec[0] << ", " << strvec[1]
                      << '\n';
            return;
        }

        auto name = "tx_" + strvec[2] + "_to_" + strvec[1];
        if (!opt.prefix.empty()) {
            name = opt.prefix + '_' + name;
        }
        Link* lnk;
        const int code = readPtiInteger(strvec3[6]);
        switch (code) {
            case 0:
                lnk = gLinkfactory->makeTypeObject();
                break;
            case 1:
                lnk = new links::AdjustableTransformer();
                lnk->set("mode", "voltage");
                break;
            case 2:
                lnk = new links::AdjustableTransformer();
                lnk->set("mode", "mvar");
                break;
            case 3:
                lnk = new links::AdjustableTransformer();
                lnk->set("mode", "mw");
                break;
            default:
                parentObject->log(parentObject,
                                  PrintLevel::WARNING,
                                  "Unrecognized link code assuming transformer" +
                                      std::to_string(code));
                lnk = gLinkfactory->makeTypeObject();
                break;
        }

        lnk->updateBus(bus1, 1);
        lnk->updateBus(bus2, 2);
        lnk->setName(name);

        parentObject->add(lnk);

        // skip the load flow area and loss zone and circuit for now

        // get the branch impedance

        const auto resistance = numeric_conversion<double>(strvec2[0], 0.0);
        const auto reactance = numeric_conversion<double>(strvec2[1], 0.0);

        lnk->set("r", resistance);
        lnk->set("x", reactance);
        // get line capacitance
        auto val = numeric_conversion<double>(strvec[5], 0.0);
        lnk->set("b", val);

        const int status = readPtiInteger(strvec[11]);
        if (status == 0) {
            lnk->disable();
        } else if (status > 1) {
            // TODO(phlpt): Handle the other conditions for three-way transformers.
        }

        // TODO(phlpt): Get the other parameters; not critical for power flow.

        val = numeric_conversion<double>(strvec3[0], 0.0);
        if (val != 0) {
            lnk->set("tap", val);
        }
        val = numeric_conversion<double>(strvec3[2], 0.0);
        if (val != 0) {
            lnk->set("tapangle", val);
        }
    }

}  // namespace
}  // namespace griddyn
