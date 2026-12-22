/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "core/CoreExceptions.h"
#include "fileInput.h"
#include "griddyn/links/LccDcLine.h"
#include "readerHelper.h"
#include <string>

namespace griddyn {

/// Construct and attach an LCC DC line with rectifier and inverter bus connections.
inline links::LccDcLine* addLccDcLine(CoreObject* parent,
                                      GridBus* rectifier,
                                      GridBus* inverter,
                                      const std::string& name,
                                      const links::LccDcLine::Data& data,
                                      double basePower)
{
    auto* line = new links::LccDcLine(name, data);
    line->set("basepower", basePower, units::MW);
    line->updateBus(rectifier, 1);
    line->updateBus(inverter, 2);
    if (data.control == links::LccDcLine::Control::Blocked || !data.valid()) {
        line->switchMode(1, true);
        line->switchMode(2, true);
    }
    auto* linkParent = getReaderLinkParent(parent, line);
    try {
        linkParent->add(line);
    }
    catch (const ObjectAddFailure&) {
        addToParentWithRename(line, linkParent);
    }
    line->updateLocalCache();
    return line;
}

}  // namespace griddyn
