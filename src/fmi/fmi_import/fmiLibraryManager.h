/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>

class FmiLibrary;
class Fmi2ModelExchangeObject;
class Fmi2CoSimObject;

/** singleton class for managing fmi library objects*/
class FmiLibraryManager {
  private:
    std::map<std::string, std::shared_ptr<FmiLibrary>> libraries;
    std::map<std::string, std::string> quickReferenceLibraries;
    mutable std::mutex libraryLock;

  public:
    ~FmiLibraryManager();
    /// Load or retrieve the cached FMI library at the supplied location.
    std::shared_ptr<FmiLibrary> getLibrary(const std::string& libFile);
    /// Create a model-exchange FMU instance using the supplied identifier.
    std::unique_ptr<Fmi2ModelExchangeObject>
        createModelExchangeInstance(const std::string& fmuIdentifier,
                                    const std::string& objectName);
    /// Create a co-simulation FMU instance using the supplied identifier.
    std::unique_ptr<Fmi2CoSimObject> createCoSimulationInstance(const std::string& fmuIdentifier,
                                                                const std::string& objectName);
    /// Load FMU shortcuts from the supplied bookmark file.
    void loadBookmarkFile(const std::string& bookmarksFile);
    /// Register a shortcut name for an FMU location.
    void addShortcut(const std::string& name, const std::string& fmuLocation);
    /// Return the shared FMI library manager instance.
    static FmiLibraryManager& instance();

  private:
    FmiLibraryManager();
};
