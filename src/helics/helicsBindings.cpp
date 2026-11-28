/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "helicsBindings.h"

#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectInterpreter.h"
#include "gmlc/containers/SimpleQueue.hpp"
#include "griddyn/comms/CommMessage.h"
#include "griddyn/comms/CommunicationsCore.h"
#include "griddyn/measurement/GridGrabbers.h"
#include "helicsSupport.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <complex>
#include <cstdint>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace griddyn::helicsLib {
class HelicsCommEndpoint {
  public:
    HelicsCommEndpoint(helics::Endpoint& endpoint, CoreObject& model, std::string communicator):
        endpoint(endpoint), model(model), communicator(std::move(communicator)),
        core(CommunicationsCore::instance())
    {
        core->registerTransport(this->communicator,
                                [this](CommunicationsCore::Destination destination,
                                       const CommMessage& message) {
                                    return enqueue(destination, message);
                                });
    }

    ~HelicsCommEndpoint()
    {
        core->unregisterTransport(communicator);
        for (const auto& [id, name] : peers) {
            core->releaseRemoteId(id);
        }
    }

    HelicsCommEndpoint(const HelicsCommEndpoint&) = delete;
    HelicsCommEndpoint& operator=(const HelicsCommEndpoint&) = delete;

    void validate() const
    {
        if (core->lookup(communicator) == 0) {
            throw ExecutionFailure(&model,
                                   "HELICS endpoint '" + endpoint.getName() +
                                       "' names unregistered GridDyn communicator '" +
                                       communicator + "'");
        }
    }

    bool receive()
    {
        bool delivered = false;
        while (auto incoming = endpoint.getMessage()) {
            auto message = std::make_shared<CommMessage>();
            try {
                message->fromDataString(incoming->to_string());
            }
            catch (const std::exception&) {
                message->setMessageType(CommMessage::UNKNOWN_MESSAGE_TYPE);
            }
            const auto type = message->getMessageType();
            if (type == CommMessage::UNKNOWN_MESSAGE_TYPE ||
                (!message->getPayloadPointer() &&
                 CorePayloadFactory::instance().getFactory(type) != nullptr)) {
                logging::warning(&model,
                                 "HELICS endpoint '{}' discarded an invalid CommMessage",
                                 endpoint.getName());
                continue;
            }
            const auto& source =
                incoming->original_source.empty() ? incoming->source : incoming->original_source;
            if (source.empty()) {
                logging::warning(&model,
                                 "HELICS endpoint '{}' discarded a message without a source",
                                 endpoint.getName());
                continue;
            }
            if (core->send(peerId(source), communicator, message) == SEND_SUCCESS) {
                delivered = true;
            } else {
                logging::warning(&model, "GridDyn communicator '{}' is unavailable", communicator);
            }
        }
        return delivered;
    }

    void send()
    {
        while (auto message = outgoing.pop()) {
            if (message->destination.empty()) {
                endpoint.send(message->data.data(), message->data.size());
            } else {
                endpoint.sendTo(message->data.data(), message->data.size(), message->destination);
            }
        }
    }

  private:
    int enqueue(CommunicationsCore::Destination destination, const CommMessage& message)
    {
        std::string target;
        if (const auto* name = std::get_if<std::string_view>(&destination)) {
            target = *name;
        } else if (const auto id = std::get<std::uint64_t>(destination); id != 0) {
            const std::lock_guard lock(peersMutex);
            const auto peer = peers.find(id);
            if (peer == peers.end()) {
                return DESTINATION_NOT_FOUND;
            }
            target = peer->second;
        }
        if (target.empty() && endpoint.getDefaultDestination().empty() &&
            endpoint.getDestinationTargetCount() == 0) {
            return DESTINATION_NOT_FOUND;
        }
        outgoing.push(OutgoingMessage{std::move(target), message.toDataString()});
        return SEND_SUCCESS;
    }

    std::uint64_t peerId(const std::string& source)
    {
        const std::lock_guard lock(peersMutex);
        const auto peer = std::find_if(peers.begin(), peers.end(), [&source](const auto& entry) {
            return entry.second == source;
        });
        if (peer != peers.end()) {
            return peer->first;
        }
        const auto id = core->reserveRemoteId();
        try {
            peers.emplace(id, source);
        }
        catch (...) {
            core->releaseRemoteId(id);
            throw;
        }
        return id;
    }

    struct OutgoingMessage {
        std::string destination;
        std::string data;
    };
    helics::Endpoint& endpoint;
    CoreObject& model;
    std::string communicator;
    std::shared_ptr<CommunicationsCore> core;
    std::mutex peersMutex;
    std::unordered_map<std::uint64_t, std::string> peers;
    gmlc::containers::SimpleQueue<OutgoingMessage> outgoing;
};

HelicsBindings::HelicsBindings() = default;
HelicsBindings::~HelicsBindings() = default;

namespace {
    using Json = nlohmann::json;

    struct Property {
        CoreObject* object;
        std::string name;
        const ModelField* field;
    };

    void checkMapping(const Json& info)
    {
        if (!info.is_object() || info.value("message_type", std::string{"GENERAL"}) != "GENERAL") {
            throw std::invalid_argument("expected a GENERAL mapping object");
        }
    }

    Property resolveProperty(const Json& info, CoreObject& model, const char* key = "property")
    {
        checkMapping(info);
        const auto selector = info.at("object").get<std::string>();
        auto name = info.at(key).get<std::string>();
        auto* object = locateObject(selector, &model);
        if (object == nullptr) {
            throw std::invalid_argument("unknown GridDyn object '" + selector + "'");
        }
        if (isIgnoredParameter(name)) {
            throw std::invalid_argument("property must name a GridDyn field");
        }
        const auto* field = object->getModelDescription().find(name);
        return {object, std::move(name), field};
    }

    units::unit bindingUnits(const std::string& unitName)
    {
        if (unitName.empty()) {
            return units::defunit;
        }
        const auto unit = unit_cast(units::unit_from_string(unitName));
        if (!units::is_valid(unit)) {
            throw std::invalid_argument("unknown GridDyn units '" + unitName + "'");
        }
        return unit;
    }

    std::shared_ptr<GridGrabber> makePublicationGrabber(const Property& property, units::unit unit)
    {
        auto grabbers = makeGrabbers(property.name, property.object);
        if (grabbers.size() != 1 || !grabbers.front()->loaded) {
            throw std::invalid_argument("expected one GridDyn measurement for '" + property.name +
                                        "'");
        }
        auto& grabber = grabbers.front();
        if (unit != units::defunit) {
            grabber->outputUnits = unit;
        }
        return std::move(grabber);
    }

    bool isStringProperty(const Property& property)
    {
        return property.field != nullptr && property.field->valueType() == ModelFieldType::STRING;
    }

    void checkWritable(const Property& property)
    {
        if (property.field == nullptr || !property.field->editable() ||
            property.field->valueType() == ModelFieldType::REAL_VECTOR ||
            property.field->valueType() == ModelFieldType::FLAGS) {
            throw std::invalid_argument("expected an editable scalar GridDyn property for '" +
                                        property.name + "'");
        }
    }

    void setNumericProperty(const Property& property, double value, units::unit unit)
    {
        if (property.field->kind() == ModelFieldKind::FLAG) {
            property.object->setFlag(property.name, value != 0.0);
        } else {
            property.object->set(property.name, value, unit);
        }
    }

    template<class Interface, class Bind>
    void bindInfo(Interface& interface, CoreObject& model, Bind bind)
    {
        if (interface.getInfo().empty()) {
            return;
        }
        try {
            bind(Json::parse(interface.getInfo()));
        }
        catch (const std::exception& error) {
            throw ExecutionFailure(&model,
                                   "HELICS interface '" + interface.getDisplayName() +
                                       "' has invalid info: " + error.what());
        }
    }
}  // namespace

void HelicsBindings::bind(helics::CombinationFederate& federate, CoreObject& model)
{
    using helics::DataType;
    for (int index = 0; index < federate.getPublicationCount(); ++index) {
        auto& publication = federate.getPublication(index);
        bindInfo(publication, model, [&](const Json& info) {
            const auto property = resolveProperty(info, model);
            const auto type = helics::getTypeFromString(publication.getType());
            if (info.contains("imaginary_property")) {
                if (type != DataType::HELICS_COMPLEX && type != DataType::HELICS_ANY) {
                    throw std::invalid_argument(
                        "imaginary_property requires a complex publication");
                }
                const auto unit = bindingUnits(publication.getUnits());
                auto real = makePublicationGrabber(property, unit);
                auto imaginary =
                    makePublicationGrabber(resolveProperty(info, model, "imaginary_property"),
                                           unit);
                if (real->vectorGrab || imaginary->vectorGrab) {
                    throw std::invalid_argument(
                        "complex publication requires two scalar measurements");
                }
                publications.emplace_back(
                    [&publication, real = std::move(real), imaginary = std::move(imaginary)]() {
                        publication.publish(std::complex{real->grabData(), imaginary->grabData()});
                    });
                return;
            }
            if (isStringProperty(property)) {
                publications.emplace_back([&publication, property]() {
                    publication.publish(property.object->getString(property.name));
                });
                return;
            }
            auto grabber = makePublicationGrabber(property, bindingUnits(publication.getUnits()));
            if (grabber->vectorGrab) {
                if (type != DataType::HELICS_VECTOR && type != DataType::HELICS_ANY) {
                    throw std::invalid_argument("vector measurement requires a vector publication");
                }
                publications.emplace_back([&publication, grabber = std::move(grabber)]() {
                    std::vector<double> data;
                    grabber->grabVectorData(data);
                    publication.publish(data);
                });
            } else {
                publications.emplace_back([&publication, grabber = std::move(grabber)]() {
                    publication.publish(grabber->grabData());
                });
            }
        });
    }

    for (int index = 0; index < federate.getInputCount(); ++index) {
        auto& input = federate.getInput(index);
        bindInfo(input, model, [&](const Json& info) {
            const auto property = resolveProperty(info, model);
            checkWritable(property);
            const bool complexMapping = info.contains("imaginary_property");
            const bool vectorMapping = info.contains("element");
            if ((complexMapping && vectorMapping) ||
                ((complexMapping || vectorMapping) && isStringProperty(property))) {
                throw std::invalid_argument(
                    "expected numeric properties for a complex or vector mapping");
            }
            if (complexMapping) {
                const auto imaginary = resolveProperty(info, model, "imaginary_property");
                checkWritable(imaginary);
                if (isStringProperty(imaginary)) {
                    throw std::invalid_argument("imaginary_property must be numeric");
                }
                const auto unit = bindingUnits(input.getUnits());
                incomingUpdates.emplace_back([&input, property, imaginary, unit]() {
                    if (!input.isUpdated()) {
                        return false;
                    }
                    const auto value = input.getValue<std::complex<double>>();
                    setNumericProperty(property, value.real(), unit);
                    setNumericProperty(imaginary, value.imag(), unit);
                    return true;
                });
                return;
            }
            if (vectorMapping) {
                const auto& element = info.at("element");
                if (!element.is_number_integer() || element.get<std::int64_t>() < 0) {
                    throw std::invalid_argument("element must be a nonnegative integer");
                }
                const auto offset = element.get<std::size_t>();
                const auto unit = bindingUnits(input.getUnits());
                incomingUpdates.emplace_back([&input, property, offset, unit, &model]() {
                    if (!input.isUpdated()) {
                        return false;
                    }
                    const auto values = input.getValue<std::vector<double>>();
                    if (offset >= values.size()) {
                        throw ExecutionFailure(&model,
                                               "HELICS input '" + input.getDisplayName() +
                                                   "' vector is too short for its mapped element");
                    }
                    setNumericProperty(property, values[offset], unit);
                    return true;
                });
                return;
            }
            if (isStringProperty(property)) {
                incomingUpdates.emplace_back([&input, property]() {
                    if (!input.isUpdated()) {
                        return false;
                    }
                    property.object->set(property.name, input.getValue<std::string>());
                    return true;
                });
            } else {
                const auto unit = bindingUnits(input.getUnits());
                incomingUpdates.emplace_back([&input, property, unit]() {
                    if (!input.isUpdated()) {
                        return false;
                    }
                    setNumericProperty(property, input.getValue<double>(), unit);
                    return true;
                });
            }
        });
    }

    for (int index = 0; index < federate.getEndpointCount(); ++index) {
        auto& endpoint = federate.getEndpoint(index);
        bindInfo(endpoint, model, [&](const Json& info) {
            checkMapping(info);
            if (info.contains("communicator")) {
                const auto name = info.at("communicator").get<std::string>();
                if (name.empty() || info.contains("object") || info.contains("property") ||
                    info.contains("publication_info") || info.contains("subscription_info")) {
                    throw std::invalid_argument("expected a named communicator endpoint mapping");
                }
                communicators.push_back(
                    std::make_unique<HelicsCommEndpoint>(endpoint, model, name));
                return;
            }
            const bool hasDestination = !endpoint.getDefaultDestination().empty();
            auto addSender = [&](const Json& mapping) {
                if (!hasDestination) {
                    throw std::invalid_argument("outgoing endpoint requires a default destination");
                }
                const auto property = resolveProperty(mapping, model);
                if (isStringProperty(property)) {
                    outgoingMessages.emplace_back([&endpoint, property]() {
                        endpoint.send(property.object->getString(property.name));
                    });
                } else {
                    auto grabber = makePublicationGrabber(property, units::defunit);
                    if (grabber->vectorGrab) {
                        throw std::invalid_argument("endpoint requires a scalar measurement");
                    }
                    outgoingMessages.emplace_back([&endpoint, grabber = std::move(grabber)]() {
                        endpoint.send(helics::helicsDoubleString(grabber->grabData()));
                    });
                }
            };
            auto addReceiver = [&](const Json& mapping) {
                const auto property = resolveProperty(mapping, model);
                checkWritable(property);
                incomingUpdates.emplace_back([&endpoint, property, &model]() {
                    bool updated = false;
                    while (auto message = endpoint.getMessage()) {
                        updated = true;
                        const auto value = message->to_string();
                        if (isStringProperty(property)) {
                            property.object->set(property.name, value);
                        } else {
                            double number = 0.0;
                            const auto* end = value.data() + value.size();
                            const auto result = std::from_chars(value.data(), end, number);
                            if (result.ec != std::errc{} || result.ptr != end ||
                                !std::isfinite(number)) {
                                throw ExecutionFailure(&model,
                                                       "HELICS endpoint '" + endpoint.getName() +
                                                           "' expected a numeric message");
                            }
                            setNumericProperty(property, number, units::defunit);
                        }
                    }
                    return updated;
                });
            };
            if (info.contains("publication_info") || info.contains("subscription_info")) {
                if (info.contains("publication_info")) {
                    addSender(info.at("publication_info"));
                }
                if (info.contains("subscription_info")) {
                    addReceiver(info.at("subscription_info"));
                }
            } else if (hasDestination) {
                addSender(info);
            } else {
                addReceiver(info);
            }
        });
    }
}

void HelicsBindings::validateCommunicators() const
{
    for (const auto& communicator : communicators) {
        communicator->validate();
    }
}

void HelicsBindings::publishValues() const
{
    for (const auto& publish : publications) {
        publish();
    }
}

void HelicsBindings::sendMessages() const
{
    for (const auto& send : outgoingMessages) {
        send();
    }
    for (const auto& communicator : communicators) {
        communicator->send();
    }
}

ChangeCode HelicsBindings::applyUpdates(CoreTime time) const
{
    bool changed = false;
    for (const auto& update : incomingUpdates) {
        changed |= update();
    }
    if (!communicators.empty()) {
        CommunicationsCore::instance()->setTime(time);
        for (const auto& communicator : communicators) {
            changed |= communicator->receive();
        }
    }
    return changed ? ChangeCode::PARAMETER_CHANGE : ChangeCode::NO_CHANGE;
}

}  // namespace griddyn::helicsLib
