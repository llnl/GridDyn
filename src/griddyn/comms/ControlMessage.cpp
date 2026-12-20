/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ControlMessage.h"

#include "../gridDynDefinitions.hpp"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/stringOps.h"
#include <charconv>
#include <stdexcept>
#include <string>
#include <string_view>

namespace griddyn::comms {
namespace {
    std::uint64_t parseActionId(std::string_view text)
    {
        if (text.empty()) {
            throw std::invalid_argument("empty action id");
        }
        const auto* begin = text.data();
        const auto* end = begin + text.size();
        std::uint64_t value{0};
        const auto result = std::from_chars(begin, end, value);
        if ((result.ec != std::errc{}) || (result.ptr != end)) {
            throw std::invalid_argument("invalid action id");
        }
        return value;
    }

    DPayloadFactory<ControlMessagePayload,
                    BASE_CONTROL_MESSAGE_NUMBER,
                    ControlMessagePayload::CANCEL_FAIL>
        gControlPayloadFactory("control");
}  // namespace

REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_SET, "SET", ControlMessagePayload::SET);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET, "GET", ControlMessagePayload::GET);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET_MULTIPLE,
                      "GET MULTIPLE",
                      ControlMessagePayload::GET_MULTIPLE);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET_PERIODIC,
                      "GET PERIODIC",
                      ControlMessagePayload::GET_PERIODIC);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_SET_MULTIPLE,
                      "SET MULTIPLE",
                      ControlMessagePayload::SET_MULTIPLE);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_SET_SUCCESS, "SET SUCCESS", ControlMessagePayload::SET_SUCCESS);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_SET_FAIL, "SET FAIL", ControlMessagePayload::SET_FAIL);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET_RESULT, "GET RESULT", ControlMessagePayload::GET_RESULT);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET_RESULT_MULTIPLE,
                      "GET RESULT MULTIPLE",
                      ControlMessagePayload::GET_RESULT_MULTIPLE);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_SET_SCHEDULED,
                      "SET SCHEDULED",
                      ControlMessagePayload::SET_SCHEDULED);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_GET_SCHEDULED,
                      "GET SCHEDULED",
                      ControlMessagePayload::GET_SCHEDULED);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_CANCEL, "CANCEL", ControlMessagePayload::CANCEL);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_CANCEL_SUCCESS,
                      "CANCEL SUCCESS",
                      ControlMessagePayload::CANCEL_SUCCESS);
REGISTER_MESSAGE_TYPE(MESSAGE_TYPE_CANCEL_FAIL, "CANCEL FAIL", ControlMessagePayload::CANCEL_FAIL);
std::string ControlMessagePayload::to_string(uint32_t type, uint32_t /*code*/) const
{
    std::string temp;
    switch (type) {
        case SET:
            if (m_actionID > 0) {
                temp = "(" + std::to_string(m_actionID) + ")" + m_field;
            } else {
                temp = m_field;
            }
            if (!m_units.empty()) {
                temp += '(' + m_units + ')';
            }
            temp += " = " + std::to_string(m_value) + '@' + std::to_string(m_time);
            break;
        case GET:
            temp = m_field;
            if (!m_units.empty()) {
                temp += '(' + m_units + ')';
            }
            break;
        case GET_MULTIPLE:
            for (const auto& fld : multiFields) {
                temp += ' ' + fld + ',';
            }
            if (!temp.empty()) {
                temp.pop_back();  // get rid of the last comma
            }
            break;
        case GET_PERIODIC:
            temp = m_field;
            if (!m_units.empty()) {
                temp += '(' + m_units + ')';
            }
            temp += " @" + std::to_string(m_time);
            break;
        case GET_RESULT_MULTIPLE:
            if (multiFields.size() != multiValues.size()) {
                throw std::invalid_argument("multiple result fields and values must match");
            }
            for (size_t ii = 0; ii < multiFields.size(); ++ii) {
                temp += ' ' + multiFields[ii] + '=' + std::to_string(multiValues[ii]) + ',';
            }
            if (!temp.empty()) {
                temp.pop_back();  // get rid of the last comma
            }
            break;
        case SET_SUCCESS:
        case SET_FAIL:
        case SET_SCHEDULED:
        case GET_SCHEDULED:
        case CANCEL:
        case CANCEL_SUCCESS:
        case CANCEL_FAIL:
            if (m_actionID > 0) {
                temp = std::to_string(m_actionID);
            }
            break;
        case GET_RESULT:
            temp = m_field;
            if (!m_units.empty()) {
                temp += '(' + m_units + ')';
            }
            temp += " = " + std::to_string(m_value) + '@' + std::to_string(m_time);
            break;
        default:
            break;
    }
    return temp;
}

void ControlMessagePayload::from_string(uint32_t type,
                                        uint32_t /*code*/,
                                        std::string_view fromString,
                                        size_t offset)
{
    bool vstrid = false;

    auto vstring = fromString.substr(offset);
    if (vstring.empty()) {
        switch (type) {
            case SET_SUCCESS:
            case SET_FAIL:
            case SET_SCHEDULED:
            case GET_SCHEDULED:
            case CANCEL:
            case CANCEL_SUCCESS:
            case CANCEL_FAIL:
                m_actionID = 0;
                return;
            default:
                throw std::invalid_argument("empty control message payload");
        }
    }
    if (vstring.front() == '(') {
        const auto closeParen = vstring.find_first_of(')');
        if (closeParen == std::string_view::npos) {
            throw std::invalid_argument("invalid action id");
        }
        const auto idview = vstring.substr(1, closeParen - 1);
        if (idview.empty()) {
            m_actionID = 0;
        } else {
            m_actionID = parseActionId(idview);
        }
        vstring.remove_prefix(closeParen + 1);
    }

    switch (type) {
        case SET: {
            auto svec = gmlc::utilities::stringOps::splitline(std::string{vstring}, "=@");
            auto psep = gmlc::utilities::stringOps::splitline(svec[0], "()");
            if (psep.size() > 1) {
                m_units = gmlc::utilities::stringOps::trim(psep[1]);
            }
            m_field = gmlc::utilities::stringOps::trim(psep[0]);
            m_value = gmlc::utilities::numeric_conversion(svec[1], kNullVal);
            if (svec.size() > 2) {
                m_time = gmlc::utilities::numeric_conversion(svec[2], kNullVal);
            }
        } break;
        case GET: {
            auto svec = gmlc::utilities::stringOps::splitline(std::string{vstring}, '@');
            auto psep = gmlc::utilities::stringOps::splitline(svec[0], "()");
            if (psep.size() > 1) {
                m_units = gmlc::utilities::stringOps::trim(psep[1]);
            }
            m_field = gmlc::utilities::stringOps::trim(psep[0]);

            if (svec.size() > 1) {
                m_time = gmlc::utilities::numeric_conversion(svec[1], kNullVal);
            }
        } break;
        case GET_PERIODIC: {
            auto svec = gmlc::utilities::stringOps::splitline(std::string{vstring}, '@');
            auto psep = gmlc::utilities::stringOps::splitline(svec[0], "()");
            if (psep.size() > 1) {
                m_units = gmlc::utilities::stringOps::trim(psep[1]);
            }
            m_field = gmlc::utilities::stringOps::trim(psep[0]);

            if (svec.size() > 1) {
                m_time = gmlc::utilities::numeric_conversion(svec[1], kNullVal);
            }
        } break;
        case GET_MULTIPLE: {
            multiFields = gmlc::utilities::stringOps::splitline(std::string{vstring}, ',');
            for (auto& field : multiFields) {
                field = gmlc::utilities::stringOps::trim(field);
            }
        } break;
        case GET_RESULT_MULTIPLE: {
            auto multiFieldStrings =
                gmlc::utilities::stringOps::splitline(std::string{vstring}, ',');
            multiFields.resize(0);
            multiValues.resize(0);
            for (auto& mfl : multiFieldStrings) {
                auto fsep = gmlc::utilities::stringOps::splitline(mfl, '=');
                if (fsep.size() == 2) {
                    multiFields.push_back(gmlc::utilities::stringOps::trim(fsep[0]));
                    multiValues.push_back(gmlc::utilities::numeric_conversion(fsep[1], kNullVal));
                }
            }
        } break;
        case GET_RESULT: {
            auto svec = gmlc::utilities::stringOps::splitline(std::string{vstring}, "=@");
            auto psep = gmlc::utilities::stringOps::splitline(svec[0], "()");
            if (psep.size() > 1) {
                m_units = gmlc::utilities::stringOps::trim(psep[1]);
            }
            m_field = gmlc::utilities::stringOps::trim(psep[0]);
            m_value = gmlc::utilities::numeric_conversion(svec[1], kNullVal);
            if (svec.size() > 2) {
                m_time = gmlc::utilities::numeric_conversion(svec[2], kNullVal);
            }
        } break;
        default:
            vstrid = true;
            break;
    }

    if (vstrid) {
        if (vstring.empty()) {
            m_actionID = 0;
        } else {
            m_actionID = parseActionId(vstring);
        }
    }
}

}  // namespace griddyn::comms
