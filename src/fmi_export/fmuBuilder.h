/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "core/CoreOwningPtr.hpp"
#include "runner/gridDynRunner.h"
#include <memory>
#include <string>
#include <vector>

namespace griddyn {
class ReaderInfo;

namespace fmi {
    class FmiCoordinator;

    /** object to build an FMI object from a gridDyn simulation file*/
    class FmuBuilder: public GriddynRunner {
      private:
        std::string mFmuLocation;  //!< location to place the FMU
        std::vector<unsigned int> mValueReferences;  //!< the value references
        CoreOwningPtr<FmiCoordinator>
            mCoordinator;  //!< coordinator to maintain organize everything
        std::unique_ptr<ReaderInfo> mReaderInfo;  //!< location of ReaderInfo
        std::string mExecutablePath;  //!< location of the executable making the fmu
        std::string mPlatform = "all";  //!< target platform for the fmu
        bool mKeepDirectory = false;
        /** private function for loading the subcomponents*/
        void loadComponents();
        void generateXML(const std::string& xmlfile);

      public:
        FmuBuilder();
        /// Construct the FMU builder for the supplied simulation.
        FmuBuilder(std::shared_ptr<GridDynSimulation> gds);
        virtual ~FmuBuilder();

      public:
        /// Generate the command-line parser for the FMU builder.
        virtual std::shared_ptr<CLI::App>
            generateLocalCommandLineParser(ReaderInfo& readerInformation) override final;

        /** build the FMU at the given location
    @param[in] fmuLocation optional argument to specify the location to build the FMU*/
        void makeFmu(const std::string& fmuLocation = "");
        /// Return the generated FMU output path.
        const std::string& getOutputFile() const { return mFmuLocation; }

      private:
        void copySharedLibrary(const std::string& tempdir);
    };

}  // namespace fmi
}  // namespace griddyn
