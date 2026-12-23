/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "ObjectGrabbers.h"

#include "../Generator.h"
#include "../GridArea.h"
#include "../GridBus.h"
#include "../GridSubModel.h"
#include "../Link.h"
#include "../Load.h"
#include "../Relay.h"
#include "../relays/ControlRelay.h"
#include "../relays/Sensor.h"
#include "../solvers/SolverMode.hpp"
#include "gmlc/containers/mapOps.hpp"
#include "gmlc/utilities/stringOps.h"
#include <algorithm>
#include <functional>
#include <iterator>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
using units::defunit;
using units::Hz;
using units::puA;
using units::puHz;
using units::puMW;
using units::puOhm;
using units::puV;
using units::rad;

static const fobjectPair K_NULL_OBJECT_PAIR{nullptr, defunit};
static const fvecPair K_NULL_OBJECT_VECTOR_PAIR{nullptr, defunit};

namespace {
    const auto& getStringTranslate()
    {
        static const std::map<std::string_view, std::string_view, std::less<std::string_view>>
            stringTranslate{{"v", "voltage"},
                            {"vol", "voltage"},
                            {"link", "linkreal"},
                            {"linkp", "linkreal"},
                            {"linkepower", "linereal"},
                            {"loadq", "loadreactive"},
                            {"loadreactivepower", "loadreactive"},
                            {"load", "loadreal"},
                            {"loadp", "loadreal"},
                            {"loadpower", "loadreal"},
                            {"reactivegen", "genreactive"},
                            {"genq", "genreactive"},
                            {"gen", "general"},
                            {"generation", "general"},
                            {"genp", "general"},
                            {"genpower", "general"},
                            {"realgen", "general"},
                            {"f", "freq"},
                            {"frequency", "freq"},
                            {"omega", "freq"},
                            {"a", "angle"},
                            {"phase", "angle"},
                            {"busgenerationreal", "busgenreal"},
                            {"busp", "busgenreal"},
                            {"buspower", "busgenreal"},
                            {"busgen", "busgenreal"},
                            {"busload", "busloadreal"},
                            {"busloadp", "busloadreal"},
                            {"busloadq", "busloadreactive"},
                            {"busgenerationreactive", "busgenreactive"},
                            {"busq", "busgenreactive"},
                            {"linkrealpower", "linkreal"},
                            {"linerealpower", "linkreal"},
                            {"linkp1", "linkreal"},
                            {"linkq", "linkreactive"},
                            {"linkreactivepower", "linkreactive"},
                            {"linereactivepower", "linkreactive"},
                            {"linkrealpower1", "linkreal"},
                            {"linerealpower1", "linkreal"},
                            {"linkq1", "linkreactive"},
                            {"linkreactivepower1", "linkreactive"},
                            {"linereal", "linkreal"},
                            {"linkreal1", "linkreal"},
                            {"linereactive", "linkreactive"},
                            {"linkreactive1", "linkreactive"},
                            {"linkrealpower2", "linkreal2"},
                            {"linkq2", "linkreactive2"},
                            {"linkreactivepower2", "linkreactive2"},
                            {"linkp2", "linkreal2"},
                            {"p", "real"},
                            {"power", "real"},
                            {"q", "reactive"},
                            {"impedance", "z"},
                            {"admittance", "y"},
                            {"impedance1", "z"},
                            {"admittance1", "y"},
                            {"z1", "z"},
                            {"y1", "y"},
                            {"impedance2", "z2"},
                            {"admittance2", "y2"},
                            {"status", "connected"},
                            {"breaker", "switch"},
                            {"breaker1", "switch"},
                            {"switch1", "switch"},
                            {"breaker2", "switch2"},
                            {"i", "current"},
                            {"i1", "current"},
                            {"current1", "current"},
                            {"currentangle1", "currentangle"},
                            {"iangle", "currentangle"},
                            {"iangle2", "currentangle2"},
                            {"i2", "current2"},
                            {"imagcurrent1", "imagcurrent"},
                            {"realcurrent1", "realcurrent"},
                            {"lossreal", "loss"},
                            {"angle1", "angle"},
                            {"absangle1", "absangle"},
                            {"voltage1", "voltage"},
                            {"v1", "voltage"},
                            {"v2", "voltage2"},
                            {"output0", "output"},
                            {"cv", "output"},
                            {"o0", "output"},
                            {"currentvalue", "output"},
                            {"deriv0", "deriv"},
                            {"dodt", "deriv"},
                            {"dodt0", "deriv"},
                            {"doutdt", "deriv"},
                            {"doutdt0", "deriv"},
                            {"busvoltage1", "voltage"},
                            {"busvoltage2", "voltage2"},
                            {"busangle1", "busangle"},
                            {"angle2", "busangle2"},
                            {"voltages", "voltage"},
                            {"angles", "angle"}};
        return stringTranslate;
    }
}  // namespace

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> OBJECT_FUNCTIONS{
    {"connected",
     {[](CoreObject* obj) {
          return static_cast<double>(static_cast<GridComponent*>(obj)->isConnected());
      },
      defunit}},
    {"enabled",
     {[](CoreObject* obj) {
          return static_cast<double>(static_cast<GridComponent*>(obj)->isEnabled());
      },
      defunit}},
    {"armed",
     {[](CoreObject* obj) {
          return static_cast<double>(static_cast<GridComponent*>(obj)->isArmed());
      },
      defunit}},
    {"output",
     {[](CoreObject* obj) { return static_cast<GridComponent*>(obj)->getOutput(0); }, defunit}},
    {"deriv",
     {[](CoreObject* obj) {
          return static_cast<GridComponent*>(obj)->getDoutdt(noInputs,
                                                             emptyStateData,
                                                             cLocalSolverMode,
                                                             0);
      },
      defunit}}};

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> BUS_FUNCTIONS{
    {"voltage", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getVoltage(); }, puV}},
    {"angle", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getAngle(); }, rad}},
    {"busangle", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getAngle(); }, rad}},
    {"freq", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getFreq(); }, puHz}},
    {"busfreq", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getFreq(); }, puHz}},
    {"general",
     {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getGenerationReal(); }, puMW}},
    {"genreactive",
     {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getGenerationReactive(); }, puMW}},
    {"loadreal", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getLoadReal(); }, puMW}},
    {"loadreactive",
     {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getLoadReactive(); }, puMW}},
    {"linkreal", {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getLinkReal(); }, puMW}},
    {"linkreactive",
     {[](CoreObject* obj) { return static_cast<GridBus*>(obj)->getLinkReactive(); }, puMW}},
};

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> AREA_FUNCTIONS{
    {"avgfreq", {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getAvgFreq(); }, puHz}},
    {"general",
     {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getGenerationReal(); }, puMW}},
    {"genreactive",
     {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getGenerationReactive(); }, puMW}},
    {"loadreal",
     {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getLoadReal(); }, puMW}},
    {"loadreactive",
     {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getLoadReactive(); }, puMW}},
    {"loss", {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getLoss(); }, puMW}},
    {"tieflow",
     {[](CoreObject* obj) { return static_cast<GridArea*>(obj)->getTieFlowReal(); }, puMW}},
};

static const std::map<std::string_view, fvecPair, std::less<std::string_view>> AREA_VEC_FUNCTIONS{
    {"voltage",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getVoltage(data);
      },
      puV}},
    {"angle",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getAngle(data);
      },
      rad}},
    {"freq",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getFreq(data);
      },
      puHz}},
    {"busfreq",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getFreq(data);
      },
      puHz}},
    {"busgenreal",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getBusGenerationReal(data);
      },
      puMW}},
    {"busgenreactive",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getBusGenerationReactive(data);
      },
      puMW}},
    {"busloadreal",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getBusLoadReal(data);
      },
      puMW}},
    {"busloadreactive",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getBusLoadReactive(data);
      },
      puMW}},
    {"linkreal",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getLinkRealPower(data);
      },
      puMW}},
    {"linkreactive",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getLinkReactivePower(data);
      },
      puMW}},
    {"linkloss",
     {[](CoreObject* obj, std::vector<double>& data) {
          return static_cast<GridArea*>(obj)->getLinkLoss(data);
      },
      puMW}},

};

namespace {
    const auto& getGridAreaVecDescFunctions()
    {
        static const std::map<std::string_view, descVecFunc, std::less<std::string_view>>
            areaVecDescFunctions{
                {"voltage",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"angle",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"freq",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"busfreq",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"busgenreal",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"busgenreactive",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"busloadreal",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"busloadreactive",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getBusName(desc);
                 }},
                {"linkreal",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getLinkName(desc);
                 }},
                {"linkreactive",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getLinkName(desc);
                 }},
                {"linkloss",
                 [](CoreObject* obj, stringVec& desc) {
                     return static_cast<GridArea*>(obj)->getLinkName(desc);
                 }},
            };
        return areaVecDescFunctions;
    }

    const auto& getSecondaryFunctions()
    {
        static const std::map<std::string_view, fobjectPair, std::less<std::string_view>>
            secondaryFunctions{
                {"real",
                 {[](CoreObject* obj) { return static_cast<GridSecondary*>(obj)->getRealPower(); },
                  puMW}},
                {"reactive",
                 {[](CoreObject* obj) {
                      return static_cast<GridSecondary*>(obj)->getReactivePower();
                  },
                  puMW}},
                {"voltage",
                 {[](CoreObject* obj) {
                      return static_cast<GridSecondary*>(obj)->getBus()->getVoltage();
                  },
                  puV}},
                {"busvoltage",
                 {[](CoreObject* obj) {
                      return static_cast<GridSecondary*>(obj)->getBus()->getVoltage();
                  },
                  puV}},
                {"busangle",
                 {[](CoreObject* obj) {
                      return static_cast<GridSecondary*>(obj)->getBus()->getAngle();
                  },
                  rad}},
                {"busfreq",
                 {[](CoreObject* obj) {
                      return static_cast<GridSecondary*>(obj)->getBus()->getFreq();
                  },
                  puHz}},
            };
        return secondaryFunctions;
    }
}  // namespace

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> LOAD_FUNCTIONS{
    {"loadreal",
     {[](CoreObject* obj) { return static_cast<GridLoad*>(obj)->getRealPower(); }, puMW}},
    {"loadreactive",
     {[](CoreObject* obj) { return static_cast<GridLoad*>(obj)->getReactivePower(); }, puMW}},
};

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> GEN_FUNCTIONS{
    {"general",
     {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getRealPower(); }, puMW}},
    {"genreactive",
     {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getReactivePower(); }, puMW}},
    {"pset", {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getPset(); }, puMW}},
    {"adjup",
     {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getAdjustableCapacityUp(); },
      puMW}},
    {"adjdown",
     {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getAdjustableCapacityDown(); },
      puMW}},
    {"pmax", {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getPmax(); }, puMW}},
    {"pmin", {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getPmin(); }, puMW}},
    {"qmax", {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getQmax(); }, puMW}},
    {"qmin", {[](CoreObject* obj) { return static_cast<Generator*>(obj)->getQmin(); }, puMW}},
    {"freq",
     {[](CoreObject* obj) {
          return static_cast<Generator*>(obj)->getFreq(emptyStateData, cLocalSolverMode);
      },
      puHz}},
    {"angle",
     {[](CoreObject* obj) {
          return static_cast<Generator*>(obj)->getAngle(emptyStateData, cLocalSolverMode);
      },
      rad}},
};

static const std::map<std::string_view, fobjectPair, std::less<std::string_view>> LINK_FUNCTIONS{
    {"real", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealPower(1); }, puMW}},
    {"reactive",
     {[](CoreObject* obj) { return static_cast<Link*>(obj)->getReactivePower(1); }, puMW}},
    {"linkreal", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealPower(1); }, puMW}},
    {"linkreactive",
     {[](CoreObject* obj) { return static_cast<Link*>(obj)->getReactivePower(1); }, puMW}},
    {"z", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getTotalImpedance(1); }, puOhm}},
    {"y",
     {[](CoreObject* obj) { return 1.0 / (static_cast<Link*>(obj)->getTotalImpedance(1)); },
      units::pu* units::S}},
    {"r", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealImpedance(1); }, puOhm}},
    {"x", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getImagImpedance(1); }, puOhm}},
    {"current", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getCurrent(1)); }, puA}},
    {"realcurrent",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getRealCurrent(1)); }, puA}},
    {"imagcurrent",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getImagCurrent(1)); }, puA}},
    {"currentangle",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getCurrentAngle(1)); }, rad}},
    {"voltage", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getVoltage(1)); }, puV}},
    {"busangle", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getBusAngle(1)); }, rad}},
    {"busfreq",
     {[](CoreObject* obj) {
          const auto* bus = static_cast<Link*>(obj)->getTerminalBus(1);
          return bus != nullptr ? bus->getFreq() : kNullVal;
      },
      puHz}},
    // functions for to side
    {"real2", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealPower(2); }, puMW}},
    {"reactive2",
     {[](CoreObject* obj) { return static_cast<Link*>(obj)->getReactivePower(2); }, puMW}},
    {"linkreal2", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealPower(2); }, puMW}},
    {"linkreactive2",
     {[](CoreObject* obj) { return static_cast<Link*>(obj)->getReactivePower(2); }, puMW}},
    {"z2", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getTotalImpedance(2); }, puOhm}},
    {"y2",
     {[](CoreObject* obj) { return 1.0 / (static_cast<Link*>(obj)->getTotalImpedance(2)); },
      units::pu* units::S}},
    {"r2", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getRealImpedance(2); }, puOhm}},
    {"x2", {[](CoreObject* obj) { return static_cast<Link*>(obj)->getImagImpedance(2); }, puOhm}},
    {"current2", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getCurrent(2)); }, puA}},
    {"realcurrent2",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getRealCurrent(2)); }, puA}},
    {"imagcurrent2",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getImagCurrent(2)); }, puA}},
    {"currentangle2",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getCurrentAngle(2)); }, rad}},
    {"voltage2", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getVoltage(2)); }, puV}},
    {"busangle2", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getBusAngle(2)); }, rad}},
    {"busfreq2",
     {[](CoreObject* obj) {
          const auto* bus = static_cast<Link*>(obj)->getTerminalBus(2);
          return bus != nullptr ? bus->getFreq() : kNullVal;
      },
      puHz}},
    // non numbered fields
    {"angle", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getAngle()); }, rad}},
    {"loss", {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getLoss()); }, puMW}},
    {"lossreactive",
     {[](CoreObject* obj) { return (static_cast<Link*>(obj)->getReactiveLoss()); }, puMW}},
    {"attached",
     {[](CoreObject* obj) {
          return static_cast<double>(
              ((!static_cast<Link*>(obj)->checkFlag(Link::SWITCH1_OPEN_FLAG)) ||
               (!static_cast<Link*>(obj)->checkFlag(Link::SWITCH2_OPEN_FLAG))) &&
              (static_cast<Link*>(obj)->isEnabled()));
      },
      defunit}},
};

static std::string_view translateField(std::string_view field)
{
    const auto& stringTranslate = getStringTranslate();
    const auto translatedField = stringTranslate.find(field);
    return (translatedField != stringTranslate.end()) ? translatedField->second : field;
}

/// Resolve a scalar field getter and its units for a generic grid component.
fobjectPair getObjectFunction(const GridComponent* comp, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    auto funcfind = OBJECT_FUNCTIONS.find(nfstr);
    if (funcfind != OBJECT_FUNCTIONS.end()) {
        return funcfind->second;
    }
    std::string fld;
    auto num = gmlc::utilities::stringOps::trailingStringInt(field, fld);
    if ((fld == "output") || (fld == "o") || (fld == "out")) {
        return {[num](CoreObject* obj) { return static_cast<GridComponent*>(obj)->getOutput(num); },
                defunit};
    }
    if ((fld == "deriv") || (fld == "dodt") || (fld == "doutdt")) {
        return {[num](CoreObject* obj) {
                    return static_cast<GridComponent*>(obj)->getDoutdt(noInputs,
                                                                       emptyStateData,
                                                                       cLocalSolverMode,
                                                                       num);
                },
                defunit};
    }

    // try to lookup named outputs
    const index_t outIndex = comp->lookupOutputIndex(field);
    if (outIndex != kNullLocation) {
        return {[outIndex](CoreObject* obj) {
                    return static_cast<GridComponent*>(obj)->getOutput(outIndex);
                },
                defunit};
    }
    return K_NULL_OBJECT_PAIR;
}

/// Resolve a scalar measurement function and units for a bus.
fobjectPair getObjectFunction(const GridBus* bus, std::string_view field)
{
    const std::string_view nfstr = translateField(field);

    auto funcfind = BUS_FUNCTIONS.find(nfstr);
    if (funcfind != BUS_FUNCTIONS.end()) {
        return funcfind->second;
    }
    return getObjectFunction(static_cast<const GridComponent*>(bus), field);
}

/// Resolve a scalar measurement function and units for a load.
fobjectPair getObjectFunction(const GridLoad* loadObject, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    const auto& secondaryFunctions = getSecondaryFunctions();
    auto funcfindsec = secondaryFunctions.find(nfstr);
    if (funcfindsec != secondaryFunctions.end()) {
        return funcfindsec->second;
    }
    auto funcfind = LOAD_FUNCTIONS.find(nfstr);
    if (funcfind != LOAD_FUNCTIONS.end()) {
        return funcfind->second;
    }

    return getObjectFunction(static_cast<const GridComponent*>(loadObject), field);
}

/// Resolve a scalar measurement function and units for a generator.
fobjectPair getObjectFunction(const Generator* gen, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    const auto& secondaryFunctions = getSecondaryFunctions();
    auto funcfindsec = secondaryFunctions.find(nfstr);
    if (funcfindsec != secondaryFunctions.end()) {
        return funcfindsec->second;
    }
    auto funcfind = GEN_FUNCTIONS.find(nfstr);
    if (funcfind != GEN_FUNCTIONS.end()) {
        return funcfind->second;
    }

    return getObjectFunction(static_cast<const GridComponent*>(gen), field);
}

/// Resolve a scalar measurement function and units for a grid area.
fobjectPair getObjectFunction(const GridArea* area, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    auto funcfind = AREA_FUNCTIONS.find(nfstr);
    if (funcfind != AREA_FUNCTIONS.end()) {
        return funcfind->second;
    }

    return getObjectFunction(static_cast<const GridComponent*>(area), field);
}

/// Resolve a scalar measurement function and units for a network link.
fobjectPair getObjectFunction(const Link* lnk, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    auto funcfind = LINK_FUNCTIONS.find(nfstr);
    if (funcfind != LINK_FUNCTIONS.end()) {
        return funcfind->second;
    }

    return getObjectFunction(static_cast<const GridComponent*>(lnk), field);
}

/// Resolve a scalar measurement function and units for a relay.
fobjectPair getObjectFunction(const Relay* rel, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    auto funcfind = OBJECT_FUNCTIONS.find(nfstr);
    if (funcfind != OBJECT_FUNCTIONS.end()) {
        return funcfind->second;
    }

    std::string fld;
    const int num = gmlc::utilities::stringOps::trailingStringInt(field, fld, 0);
    fobjectPair retPair(nullptr, defunit);
    if ((field == "cv") || (field == "currentvalue") || (field == "value") || (field == "output")) {
        retPair.first = [](CoreObject* obj) -> double {
            return static_cast<Relay*>(obj)->getOutput(0);
        };
    } else if (fld == "status") {
        retPair.first = [num](CoreObject* obj) {
            return static_cast<double>(static_cast<Relay*>(obj)->getConditionStatus(num));
        };
    } else if ((fld == "block") || (fld == "b")) {
        if (dynamic_cast<const Sensor*>(rel) != nullptr) {
            retPair.first = [=](CoreObject* obj) {
                return static_cast<Sensor*>(obj)->getBlockOutput(emptyStateData,
                                                                 cLocalSolverMode,
                                                                 num);
            };
        }
    } else if ((fld == "blockderiv") || (fld == "dblockdt") || (fld == "dbdt")) {
        if (dynamic_cast<const Sensor*>(rel) != nullptr) {
            retPair.first = [=](CoreObject* obj) {
                return static_cast<Sensor*>(obj)->getBlockDerivOutput(emptyStateData,
                                                                      cLocalSolverMode,
                                                                      num);
            };
        }
    } else if ((fld == "condition") || (fld == "c")) {
        retPair.first = [num](CoreObject* obj) {
            return static_cast<Relay*>(obj)->getConditionValue(num);
        };
    } else if ((fld == "input") || (fld == "i")) {
        if (dynamic_cast<const Sensor*>(rel) != nullptr) {
            retPair.first = [num](CoreObject* obj) {
                return static_cast<Sensor*>(obj)->getInput(emptyStateData, cLocalSolverMode, num);
            };
        }
    } else {
        if (dynamic_cast<const relays::ControlRelay*>(rel) != nullptr) {
            if ((fld == "point") || (fld == "measurement")) {
                retPair.first = [num](CoreObject* obj) {
                    return static_cast<relays::ControlRelay*>(obj)->getMeasurement(num);
                };
            } else {
                // try to lookup named output for control relays
                const index_t outIndex =
                    static_cast<const relays::ControlRelay*>(rel)->findMeasurement(field);
                if (outIndex != kNullLocation) {
                    retPair.first = [outIndex](CoreObject* obj) {
                        return static_cast<relays::ControlRelay*>(obj)->getMeasurement(outIndex);
                    };
                }
            }
        }
        return getObjectFunction(static_cast<const GridComponent*>(rel), field);
    }

    return retPair;
}

/// Resolve a scalar measurement function and units for a submodel.
fobjectPair getObjectFunction(const GridSubModel* sub, std::string_view field)
{
    return getObjectFunction(static_cast<const GridComponent*>(sub), field);
}

/// Resolve a generic vector-valued grid component measurement function.
fvecPair getObjectVectorFunction(const GridComponent* /*comp*/, std::string_view field)
{
    if (field == "outputs") {
        return {[](CoreObject* obj, std::vector<double>& data) {
                    auto dataoutputs =
                        static_cast<GridComponent*>(obj)->getOutputs(noInputs,
                                                                     emptyStateData,
                                                                     cLocalSolverMode);
                    data.clear();
                    std::copy(dataoutputs.begin(), dataoutputs.end(), std::back_inserter(data));
                },
                defunit};
    }
    return K_NULL_OBJECT_VECTOR_PAIR;
}

/// Resolve an area-level vector measurement function and its units.
fvecPair getObjectVectorFunction(const GridArea* area, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    auto funcfind = AREA_VEC_FUNCTIONS.find(nfstr);
    if (funcfind != AREA_VEC_FUNCTIONS.end()) {
        return funcfind->second;
    }
    return getObjectVectorFunction(static_cast<const GridComponent*>(area), field);
}

std::string_view canonicalGrabberField(std::string_view field)
{
    const auto& aliases = getStringTranslate();
    const auto found = aliases.find(field);
    return found == aliases.end() ? field : found->second;
}

/// Resolve the description callback corresponding to a component vector measurement.
descVecFunc getObjectVectorDescFunction(const GridComponent* comp, std::string_view /*field*/)
{
    static_cast<void>(comp);
    return nullptr;
}

/// Resolve the description callback for the requested area vector field.
descVecFunc getObjectVectorDescFunction(const GridArea* /*area*/, std::string_view field)
{
    const std::string_view nfstr = translateField(field);
    const auto& areaVecDescFunctions = getGridAreaVecDescFunctions();
    auto funcfind = areaVecDescFunctions.find(nfstr);
    if (funcfind != areaVecDescFunctions.end()) {
        return funcfind->second;
    }
    return nullptr;
}

}  // namespace griddyn
