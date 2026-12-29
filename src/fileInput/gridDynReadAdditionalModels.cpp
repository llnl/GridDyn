/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "core/CoreExceptions.h"
#include "core/CoreOwningPtr.hpp"
#include "core/ObjectFactory.hpp"
#include "gmlc/utilities/stringOps.h"
#include "gridDynReadDyrModels.h"
#include "griddyn/Exciter.h"
#include "griddyn/GenModel.h"
#include "griddyn/Generator.h"
#include "griddyn/GridBus.h"
#include "griddyn/Load.h"
#include "griddyn/VoltageCompensator.h"
#include "griddyn/loads/ImportedInductionMotor.h"
#include "griddyn/loads/LoadTemplateAdapters.h"
#include "griddyn/voltagecompensators/VoltageCompensatorIeeeVC.h"
#include "utilities/NumericParser.hpp"
#include <array>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace griddyn::detail {
namespace {
    std::vector<double>
        parameters(const stringVec& tokens, std::size_t count, const std::string& name)
    {
        if (tokens.size() != count + 3U) {
            throw InvalidParameterValue(name + " requires " + std::to_string(count) +
                                        " parameters");
        }
        std::vector<double> values;
        for (std::size_t index = 3; index < tokens.size(); ++index) {
            const auto value = parseRealToken(tokens[index]);
            if (!value) {
                throw InvalidParameterValue(name + " invalid parameter " +
                                            std::to_string(index - 2));
            }
            values.push_back(value.value);
        }
        return values;
    }
    template<class Model, std::size_t Count>
    void apply(Model& model,
               const std::array<std::string_view, Count>& names,
               const std::vector<double>& values)
    {
        for (std::size_t index = 0; index < Count; ++index) {
            model.set(names[index], values[index]);
        }
    }
    Generator* generator(CoreObject* network, const stringVec& tokens, const std::string& name)
    {
        auto* source = findDynamicGenerator(network, tokens[0], tokens[2]);
        if (source == nullptr) {
            throw InvalidParameterValue(name + " could not match bus " + tokens[0] + " machine " +
                                        tokens[2]);
        }
        return source;
    }
    void replaceNegativeGenerator(CoreObject* network,
                                  const stringVec& tokens,
                                  std::unique_ptr<loads::ImportedInductionMotor> motor,
                                  const std::string& name)
    {
        auto* source = generator(network, tokens, name);
        auto* bus = dynamic_cast<GridBus*>(source->getParent());
        const double power = -source->getRealPower() * source->get("basepower");
        if (bus == nullptr || power >= 0.0) {
            throw InvalidParameterValue(name + " requires a negative-output generator");
        }
        motor->setName(source->getName());
        motor->setUserID(source->getUserID());
        motor->set("basepower", source->get("basepower"), units::MW);
        motor->set("base", source->get("mbase", units::MW), units::MW);
        if (name == "CIMTR2") {
            motor->set("rs", source->get("rs"));
        }
        motor->set("p", -power, units::MW);
        motor->set("q", source->getReactivePower() * source->get("basepower"), units::MVAR);
        motor->setDescription(name + " induction load converted from generator " + tokens[2] +
                              " at bus " + tokens[0]);
        if (!source->isEnabled()) {
            motor->disable();
        }
        motor->validateParameters();
        // Convert one carrier, retaining the separate ordinary bus loads.
        const CoreOwningPtr<Generator> original(source);
        bus->remove(source);
        try {
            bus->add(motor.get());
        }
        catch (...) {
            bus->add(source);
            throw;
        }
        [[maybe_unused]] auto* ownedMotor = motor.release();
    }
}  // namespace
void loadAdditionalDynamicModel(CoreObject* network, stringVec& tokens)
{
    const auto name =
        gmlc::utilities::convertToUpperCase(gmlc::utilities::stringOps::removeQuotes(tokens[1]));
    if (name == "URST5T" || name == "EXDC1") {
        const auto values = parameters(tokens, name == "URST5T" ? 10U : 16U, name);
        std::unique_ptr<Exciter> model(static_cast<Exciter*>(
            CoreObjectFactory::instance()->createObject("exciter",
                                                        name == "URST5T" ? "urst5t" : "exdc1")));
        if (name == "URST5T") {
            static constexpr std::array<std::string_view, 10> names{
                "tr", "tc1", "tb1", "tc2", "tb2", "kr", "vrmax", "vrmin", "t1", "kc"};
            apply(*model, names, values);
        } else {
            static constexpr std::array<std::string_view, 16> names{"tr",
                                                                    "ka",
                                                                    "ta",
                                                                    "tb",
                                                                    "tc",
                                                                    "vrmax",
                                                                    "vrmin",
                                                                    "ke",
                                                                    "te",
                                                                    "kf",
                                                                    "tf1",
                                                                    "tf2",
                                                                    "e1",
                                                                    "se1",
                                                                    "e2",
                                                                    "se2"};
            apply(*model, names, values);
        }
        model->dynInitializeA(0.0, 0);
        generator(network, tokens, name)->add(model.get());
        [[maybe_unused]] auto* owned = model.release();
        return;
    }
    if (name == "GENTPF") {
        const auto values = parameters(tokens, 19, name);
        if (values[18] <= 0.0) {
            throw InvalidParameterValue("GENTPF Accel must be positive");
        }
        auto* source = generator(network, tokens, name);
        std::unique_ptr<GenModel> model(static_cast<GenModel*>(
            CoreObjectFactory::instance()->createObject("genmodel", "gentpf")));
        static constexpr std::array<std::string_view, 19> names{"tdop",
                                                                "tdopp",
                                                                "tqop",
                                                                "tqopp",
                                                                "h",
                                                                "d",
                                                                "xd",
                                                                "xq",
                                                                "xdp",
                                                                "xqp",
                                                                "xdpp",
                                                                "xqpp",
                                                                "xl",
                                                                "s10",
                                                                "s12",
                                                                "rs",
                                                                "rcomp",
                                                                "xcomp",
                                                                "accel"};
        apply(*model, names, values);
        model->dynInitializeA(0.0, 0);
        source->add(model.get());
        // Attaching copies static ZSOURCE into Xd/Ra; explicit dynamic values take precedence.
        model->set("xd", values[6]);
        model->set("rs", values[15]);
        [[maybe_unused]] auto* owned = model.release();
        if (values[16] != 0.0 || values[17] != 0.0) {
            auto compensation = std::make_unique<voltagecompensators::VoltageCompensatorIeeeVC>();
            compensation->set("rc", values[16]);
            compensation->set("xc", values[17]);
            source->add(compensation.get());
            [[maybe_unused]] auto* ownedCompensation = compensation.release();
        }
        return;
    }
    if (name == "MOTOR1" || name == "CIMTR2") {
        const auto values = parameters(tokens, 12, name);
        std::unique_ptr<loads::ImportedInductionMotor> motor;
        if (name == "MOTOR1") {
            motor = std::make_unique<loads::MotorLoadMOTOR1>();
            static constexpr std::array<std::string_view, 12> names{
                "ls", "lp", "ra", "tpo", "h", "d", "se1", "se2", "vt", "tv", "ft", "tf"};
            apply(*motor, names, values);
        } else {
            motor = std::make_unique<loads::MotorLoadCIMTR2>();
            static constexpr std::array<std::string_view, 12> names{
                "tp", "tpp", "h", "x0", "xp", "xpp", "xl", "e1", "se1", "e2", "se2", "d"};
            apply(*motor, names, values);
        }
        replaceNegativeGenerator(network, tokens, std::move(motor), name);
        return;
    }
    if (name == "CIM5BL") {
        const auto values = parameters(tokens, 20, name);
        const auto busId = parseIntegerField<int>(tokens[0]);
        if (!busId || busId.value <= 0) {
            throw InvalidParameterValue("CIM5BL invalid bus number " + tokens[0]);
        }
        auto* bus = dynamic_cast<GridBus*>(network->getRoot()->findByUserID("bus", busId.value));
        if (bus == nullptr) {
            throw InvalidParameterValue("CIM5BL bus was not found");
        }
        auto loadId = gmlc::utilities::stringOps::removeQuotes(tokens[2]);
        gmlc::utilities::stringOps::trimString(loadId);
        GridLoad* source = nullptr;
        for (index_t index = 0; bus->getLoad(index) != nullptr; ++index) {
            auto* load = bus->getLoad(index);
            if (load->getName() == bus->getName() + "_load_" + loadId ||
                load->getName() == loadId) {
                source = load;
                break;
            }
        }
        if (source == nullptr) {
            throw InvalidParameterValue("CIM5BL could not match bus " + tokens[0] + " load " +
                                        loadId);
        }
        if (source->isFixedShunt() || !loads::supportsCharacteristicReplacement(*source)) {
            throw InvalidParameterValue("CIM5BL requires an ordinary load characteristic");
        }
        auto motor = std::make_unique<loads::MotorLoadCIM5BL>();
        source->GridLoad::clone(motor.get());
        static constexpr std::array<std::string_view, 20> names{"it",   "ra",    "xa", "xm",
                                                                "r1",   "x1",    "r2", "x2",
                                                                "e1",   "se1",   "e2", "se2",
                                                                "base", "pmult", "h",  "vi",
                                                                "ti",   "tb",    "d",  "tnom"};
        apply(*motor, names, values);
        // MBASE is in MVA; all circuit/torque parameters are on that base.
        motor->set("base", values[12], units::MW);
        motor->set("p", source->getRealPower(1.0) * source->get("basepower"), units::MW);
        motor->validateParameters();
        bus->replaceLoad(source, motor.get());
        [[maybe_unused]] auto* owned = motor.release();
        return;
    }
    throw InvalidParameterValue("unknown additional dynamic model " + name);
}
}  // namespace griddyn::detail
