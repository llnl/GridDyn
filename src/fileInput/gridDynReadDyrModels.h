/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "core/coreDefinitions.hpp"
#include <string_view>

namespace griddyn {
class CoreObject;
class Generator;
class LoadTemplateManager;

namespace detail {
    /** Read the explicit URST5T, EXDC1, GENTPF, CIM5BL, CIMTR2 and MOTOR1 schemas. */
    void loadAdditionalDynamicModel(CoreObject* network, stringVec& tokens);
    Generator*
        findDynamicGenerator(CoreObject* network, std::string_view bus, std::string_view machine);

    /** Build a documented reference profile for an explicit DYD def record.
     * These profiles are not assertions of PSLF-version default parity.
     */
    bool makeControllerReferencePayload(std::string_view modelName, stringVec& payload);

    /** Load one normalized DYR-style model record using the existing model loaders.
     *
     * @return true when the model type is recognized; model-specific validation
     *         errors are reported by throwing InvalidParameterValue.
     * @param loadTemplates When provided, collect IEEL load records for later
     *        scope resolution instead of immediately assigning their characteristic.
     */
    bool loadDyrModelRecord(CoreObject* parentObject,
                            stringVec& lineTokens,
                            bool disableStabilizers,
                            count_t& zeroGainStabilizers,
                            bool alignInitialPset = false,
                            LoadTemplateManager* loadTemplates = nullptr);
}  // namespace detail
}  // namespace griddyn
