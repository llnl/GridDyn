# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
#
# Copyright (c) 2014-2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
#
# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

find_package(
    HELICS
    3.7.1
    CONFIG
    REQUIRED
    GLOBAL
    HINTS
    "${HELICS_INSTALL_PATH}"
    "$ENV{HELICS_INSTALL_PATH}"
)

if(NOT TARGET HELICS::helicscpp)
    message(FATAL_ERROR "GridDyn requires HELICS built with HELICS_BUILD_CXX_SHARED_LIB=ON.")
endif()
