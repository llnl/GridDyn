/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "gmlc/containers/mapOps.hpp"
#include <mutex>
#include <unordered_map>
#include <utility>

namespace utilities {
/** class to contain a dictionary in a thread safe manner
 */
template<typename keyType, typename dataType>
class dataDictionary {
  private:
    std::unordered_map<keyType, dataType> mValues;
    mutable std::mutex mDataLock;

  public:
    dataDictionary() = default;
    /** update the value corresponding to a key
    @param[in] key the lookup value
    @param[in] data the new value
    */
    void update(keyType key, const dataType& data)
    {
        std::lock_guard<std::mutex> updateLock(mDataLock);
        mValues[key] = data;
    }
    /** Move a value into the entry for the given key.
    @param[in] key the lookup value
    @param[in] data the new value
    */
    void update(keyType key, dataType&& data)
    {
        std::lock_guard<std::mutex> updateLock(mDataLock);
        mValues[key] = std::move(data);
    }
    /** erase a value from the dictionary
    @param[in] key the lookup value to erase data for
    */
    void erase(keyType key)
    {
        std::lock_guard<std::mutex> updateLock(mDataLock);
        auto found = mValues.find(key);
        if (found != mValues.end()) {
            mValues.erase(found);
        }
    }
    /** copy a value from one key to another
    @param[in] origKey the key containing the source value
    @param[in] newKey the key to copy the value to
    */
    void copy(keyType origKey, keyType newKey)  // NOLINT(build/include_what_you_use)
    {
        std::lock_guard<std::mutex> updateLock(mDataLock);
        auto found = mValues.find(origKey);
        if (found != mValues.end()) {
            mValues[newKey] = found->second;
        }
    }
    /** thread safe function to get the values */
    dataType query(keyType key) const
    {
        std::lock_guard<std::mutex> updateLock(mDataLock);
        return mapFind(mValues, key, dataType());
    }
    /** Return a copy of the value with the same locking and default as query. */
    dataType operator[](keyType key) const { return query(key); }
};

}  // namespace utilities
