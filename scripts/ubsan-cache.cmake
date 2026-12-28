# SPDX-License-Identifier: BSD-3-Clause

set(CMAKE_C_FLAGS "-fsanitize=undefined -g"
    CACHE STRING "Flags used by the compiler during all build types."
)
set(CMAKE_CXX_FLAGS "-fsanitize=undefined -g"
    CACHE STRING "Flags used by the compiler during all build types."
)
