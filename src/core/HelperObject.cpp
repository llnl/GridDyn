/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "HelperObject.h"

#include "CoreExceptions.h"
#include "ModelDescription.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/string_viewOps.h"
#include "utilities/dataDictionary.hpp"
#include <cmath>
#include <string>
#include <string_view>
#include <utility>
namespace griddyn {
namespace {
    utilities::dataDictionary<std::uint64_t, std::string> gDescriptionDictionary;
}

// start at 100 since there are some objects that use low numbers as a check for interface number
// and the id as secondary
std::atomic<std::uint64_t> HelperObject::s_obcnt(101);

HelperObject::HelperObject() noexcept: m_oid(s_obcnt++) {}
HelperObject::~HelperObject() = default;

HelperObject::HelperObject(std::string objectName): m_oid(s_obcnt++), mName(std::move(objectName))
{
}

void HelperObject::set(std::string_view param, std::string_view val)
{
    if (isIgnoredParameter(param)) {
        return;
    }
    if ((param == "name") || (param == "rename")) {
        setName(val);
    } else if (param == "description") {
        setDescription(val);
    } else if ((param == "flags") || (param == "flag")) {
        setMultipleFlags(this, val);
    } else {
        throw(UnrecognizedParameter(param));
    }
}

void HelperObject::set(std::string_view param, double val)
{
    if (isIgnoredParameter(param)) {
        return;
    }
    if (!std::isfinite(val)) {
        throw InvalidParameterValue(param);
    }
    setFlag(param, val != 0.0);
}
void HelperObject::setDescription(std::string_view description)  // NOLINT
{
    gDescriptionDictionary.update(m_oid, std::string{description});
}

std::string HelperObject::getDescription() const
{
    return gDescriptionDictionary.query(m_oid);
}
void HelperObject::setFlag(std::string_view flag, bool /*val*/)
{
    if (!isIgnoredParameter(flag)) {
        throw(UnrecognizedParameter(flag));
    }
}
bool HelperObject::getFlag(std::string_view flag) const
{
    throw(UnrecognizedParameter(flag));
}
double HelperObject::get(std::string_view param) const
{
    return getFlag(param) ? 1.0 : 0.0;
}
void HelperObject::nameUpdate() {}
void HelperObject::makeNewOID()
{
    m_oid = ++s_obcnt;
}
CoreObject* HelperObject::getOwner() const
{
    return nullptr;
}
void setMultipleFlags(HelperObject* obj, std::string_view flags)
{
    auto lcflags = gmlc::utilities::convertToLowerCase(flags);
    auto flgs = gmlc::utilities::string_viewOps::split(lcflags);
    gmlc::utilities::string_viewOps::trim(flgs);
    for (const auto& flag : flgs) {
        if (flag.empty()) {
            continue;
        }
        if (flag.front() != '-') {
            obj->setFlag(std::string{flag}, true);
        } else {
            obj->setFlag(std::string{flag.substr(1)}, false);
        }
    }
}

}  // namespace griddyn
