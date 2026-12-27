# LLNS Copyright Start
# Copyright (c) 2014-2026, Lawrence Livermore National Security
# This work was performed under the auspices of the U.S. Department
# of Energy by Lawrence Livermore National Laboratory in part under
# Contract W-7405-Eng-48 and in part under Contract DE-AC52-07NA27344.
# Produced at the Lawrence Livermore National Laboratory.
# All rights reserved.
# For details, see the LICENSE file.
# SPDX-License-Identifier: BSD-3-Clause
# LLNS Copyright End
# All rights reserved.
# For details, see the LICENSE file.
# LLNS Copyright End

set(griddynHELICS_sources helicsBindings.cpp helicsSupport.cpp helicsRunner.cpp)

set(griddynHELICS_headers helicsBindings.h helicsRunner.h helicsSupport.h)

add_library(helicsLib STATIC ${griddynHELICS_sources} ${griddynHELICS_headers})

set_target_properties(helicsLib PROPERTIES FOLDER libraries)

target_link_libraries(helicsLib PUBLIC HELICS::helicscpp runner)
target_compile_definitions(helicsLib PUBLIC GRIDDYN_USE_HELICS_TIME_HEADER)

if(WIN32)
    set(helics_runtime_dlls "$<TARGET_FILE:HELICS::helicscpp>")
    get_target_property(helics_imported_configs HELICS::helicscpp IMPORTED_CONFIGURATIONS)
    foreach(config IN LISTS helics_imported_configs)
        get_target_property(helics_dll HELICS::helicscpp IMPORTED_LOCATION_${config})
        get_filename_component(helics_bin_dir "${helics_dll}" DIRECTORY)
        # HELICS may ship its private ZeroMQ dependency beside the native library.
        file(GLOB helics_zmq_dlls "${helics_bin_dir}/libzmq*.dll")
        list(APPEND helics_runtime_dlls ${helics_zmq_dlls})
    endforeach()
    list(REMOVE_DUPLICATES helics_runtime_dlls)
    add_custom_command(
        TARGET helicsLib
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:gridDynMain>"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${helics_runtime_dlls}
                "$<TARGET_FILE_DIR:gridDynMain>"
        VERBATIM
    )
    # Package the SDK notices with the HELICS runtime DLLs.
    set(helics_notices_dir "$<TARGET_FILE_DIR:HELICS::helicscpp>/../share/doc/HELICS")
    install(
        FILES "${helics_notices_dir}/LICENSE" "${helics_notices_dir}/NOTICE"
              "${helics_notices_dir}/THIRDPARTY_LICENSES"
        DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/doc/HELICS
        COMPONENT applications
        OPTIONAL
    )
endif()
