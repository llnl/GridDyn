/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "CoreObject.h"
#include "utilities/dataDictionary.hpp"
#include <string>

/** these objects are intended to capture extra properties about a CoreObject that are not in the
common definition such as position information, metadata, etc
*/
template<class PropertyType>
class CoreObjectProperty {
  private:
    std::string mName;
    utilities::dataDictionary<griddyn::id_type_t, PropertyType> dictionary;

  public:
    /// Create a property collection with the supplied name.
    CoreObjectProperty(const std::string& name): mName(name) {}
    /// Store this object's property value, keyed by its object ID.
    void set(griddyn::CoreObject* obj, PropertyType data) { dictionary.update(obj->getID(), data); }
    /// Look up the property value by object ID.
    PropertyType query(griddyn::CoreObject* obj) { return dictionary.query(obj->getID()); }
    /// Remove the stored property entry for this object.
    void clearProperty(griddyn::CoreObject* obj) { dictionary.erase(obj->getID()); }
};

template<class PropertyType>
using coreObjectProperty =
    CoreObjectProperty<PropertyType>;  // NOLINT(readability-identifier-naming)
/** @brief loads a position object
*@details I don't know what a grid Position object looks like yet
@param[in] npos a gridPositionObject
*/
// void loadPosition (std::shared_ptr<gridPositionInfo> npos);
