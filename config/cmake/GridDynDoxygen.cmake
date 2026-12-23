# Copyright (c) 2014-2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

find_package(Doxygen 1.9.8 REQUIRED)

set(DOXYGEN_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/doxygen-html"
    CACHE PATH "Location to put Doxygen documentation"
)

configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/config/Doxyfile.in" "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile" @ONLY
)
add_custom_target(
    doc
    COMMAND "${DOXYGEN_EXECUTABLE}" "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/docs"
    COMMENT "Generating API documentation with Doxygen (warnings are errors)"
    VERBATIM
)
