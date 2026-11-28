/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../griddyn/gridDynDefinitions.hpp"

// The Windows SDK defines SINGLE as a macro, and HELICS uses it as an enum member.
#ifdef SINGLE
#    pragma push_macro("SINGLE")
#    undef SINGLE
#    define GRIDDYN_RESTORE_SINGLE
#endif
#include "helics/application_api.hpp"
#ifdef GRIDDYN_RESTORE_SINGLE
#    pragma pop_macro("SINGLE")
#    undef GRIDDYN_RESTORE_SINGLE
#endif

namespace griddyn::helicsLib {
helics::Time gdToHelicsTime(CoreTime eventTime);

CoreTime helicsToGdTime(helics::Time federateTime);

}  // namespace griddyn::helicsLib
