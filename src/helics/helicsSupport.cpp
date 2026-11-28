/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "helicsSupport.h"


namespace griddyn::helicsLib {
helics::Time gdToHelicsTime(CoreTime eventTime)
{
    return helics::Time(eventTime.toCount(time_units::ns), time_units::ns);
}

CoreTime helicsToGdTime(helics::Time federateTime)
{
    return CoreTime(federateTime.toCount(time_units::ns), time_units::ns);
}

}  // namespace griddyn::helicsLib
