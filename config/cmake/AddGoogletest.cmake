# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
# Copyright (c) 2017-2026, Battelle Memorial Institute; Lawrence Livermore
# National Security, LLC; Alliance for Sustainable Energy, LLC.
# See the top-level NOTICE for additional details.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

#
# Build GoogleTest from the tracked submodule and provide a helper macro for registering GridDyn
# tests.
#

set(gtest_SOURCE_DIR "${PROJECT_SOURCE_DIR}/ThirdParty/googletest")
set(gtest_BINARY_DIR "${PROJECT_BINARY_DIR}/ThirdParty/googletest")

if(NOT EXISTS "${gtest_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "The googletest submodule was not found at ${gtest_SOURCE_DIR}. "
                        "Initialize/update submodules before enabling GoogleTest builds."
    )
endif()

set(gtest_force_shared_crt ON CACHE INTERNAL "")
set(BUILD_GMOCK ON CACHE INTERNAL "")
set(INSTALL_GTEST OFF CACHE INTERNAL "")
set(BUILD_SHARED_LIBS OFF CACHE INTERNAL "")
set(HAVE_STD_REGEX ON CACHE INTERNAL "")
set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "")

add_subdirectory("${gtest_SOURCE_DIR}" "${gtest_BINARY_DIR}" EXCLUDE_FROM_ALL)
griddyn_hide_cache_variables_by_prefix(gtest_ gmock_ GTEST_)

if(GOOGLE_TEST_INDIVIDUAL)
    include(GoogleTest)
endif()

# Target must already exist. An optional third argument selects quick cases; the regular and quick
# entries partition the binary so default/Continuous runs execute every enabled case once.
function(add_gtest TESTNAME TEST_LABELS)
    target_link_libraries(${TESTNAME} PUBLIC gmock_main)
    set(quick_filter "${ARGV2}")

    if(GOOGLE_TEST_INDIVIDUAL)
        # PARSE_ARGV in GoogleTest preserves a quoted list as one property value; pre-escaping it
        # would turn the labels into one literal CTest label.
        set(discovery_labels "${TEST_LABELS}")
        if(quick_filter)
            gtest_discover_tests(
                ${TESTNAME}
                TEST_PREFIX "${TESTNAME}." TEST_FILTER "-${quick_filter}"
                TEST_LIST ${TESTNAME}_regular_tests
                PROPERTIES LABELS "${discovery_labels}"
            )
            gtest_discover_tests(
                ${TESTNAME}
                TEST_PREFIX "${TESTNAME}." TEST_FILTER "${quick_filter}"
                TEST_LIST ${TESTNAME}_quick_tests
                PROPERTIES LABELS "${discovery_labels};Quick"
            )
        else()
            gtest_discover_tests(
                ${TESTNAME} TEST_PREFIX "${TESTNAME}." PROPERTIES LABELS "${discovery_labels}"
            )
        endif()
    else()
        if(quick_filter)
            add_test(NAME ${TESTNAME} COMMAND $<TARGET_FILE:${TESTNAME}>
                                              "--gtest_filter=-${quick_filter}"
            )
            add_test(NAME ${TESTNAME}.Quick COMMAND $<TARGET_FILE:${TESTNAME}>
                                                    "--gtest_filter=${quick_filter}"
            )
            set_tests_properties(${TESTNAME}.Quick PROPERTIES LABELS "${TEST_LABELS};Quick")
        else()
            add_test(NAME ${TESTNAME} COMMAND $<TARGET_FILE:${TESTNAME}>)
        endif()
        set_tests_properties(${TESTNAME} PROPERTIES LABELS "${TEST_LABELS}")
    endif()
    set_target_properties(${TESTNAME} PROPERTIES FOLDER tests)
endfunction()

hide_variable(gmock_build_tests)
hide_variable(gtest_build_samples)
hide_variable(gtest_build_tests)
hide_variable(gtest_disable_pthreads)
hide_variable(gtest_hide_internal_symbols)
hide_variable(BUILD_GMOCK)
hide_variable(BUILD_GTEST)
hide_variable(INSTALL_GTEST)

set_target_properties(gtest gtest_main gmock gmock_main PROPERTIES FOLDER "Extern")

if(MSVC AND MSVC_VERSION GREATER_EQUAL 1900)
    target_compile_definitions(gtest PUBLIC _SILENCE_TR1_NAMESPACE_DEPRECATION_WARNING)
    target_compile_definitions(gtest_main PUBLIC _SILENCE_TR1_NAMESPACE_DEPRECATION_WARNING)
    target_compile_definitions(gmock PUBLIC _SILENCE_TR1_NAMESPACE_DEPRECATION_WARNING)
    target_compile_definitions(gmock_main PUBLIC _SILENCE_TR1_NAMESPACE_DEPRECATION_WARNING)
endif()
