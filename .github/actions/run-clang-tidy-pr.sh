#!/bin/bash
# Copyright (c) 2020-2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

set -euo pipefail

ROOT_DIR=$(pwd)

is_helics_file() {
    [[ "$1" == src/helics/* || "$1" == test/helicsTests/* ]]
}

append_include_args() {
    local raw_paths="$1"
    local split_paths
    IFS=';' read -r -a split_paths <<<"$raw_paths"
    for include_dir in "${split_paths[@]}"; do
        if [[ -n "$include_dir" && -d "$include_dir" ]]; then
            TIDY_EXTRA_ARGS+=("--extra-arg=-I$include_dir")
        fi
    done
}

file_in_compile_db() {
    local source_file="$1"
    jq -e --arg file "$source_file" 'map(select(.file == $file)) | length > 0' \
        build/compile_commands.json >/dev/null
}

# A PR checkout is a merge commit whose first parent is the base branch.
# On a manual run the same diff selects the changes in the chosen commit.
git -c safe.directory="$ROOT_DIR" diff --name-only --diff-filter=ACMRT -z HEAD^1 HEAD -- \
    '*.cpp' '*.cc' '*.cxx' '*.c' ':(exclude)ThirdParty/**' >"$RUNNER_TEMP/tidy-files"
mapfile -d '' -t source_files <"$RUNNER_TEMP/tidy-files"
needs_helics=false
for line in "${source_files[@]}"; do
    if is_helics_file "$line"; then
        needs_helics=true
        break
    fi
done
filecount=${#source_files[@]}
echo "Total changed: $filecount"
tidyerr=0
if ((filecount > 0 && filecount <= 25)); then
    helics_args=()
    if [[ "$needs_helics" == true ]]; then
        helics_dir="$RUNNER_TEMP/helics"
        echo "====Build HELICS C++ library===="
        bash .github/actions/build-helics.sh "$helics_dir" clang clang++
        helics_args=(
            -DGRIDDYN_ENABLE_HELICS_EXECUTABLE=ON
            -DHELICS_INSTALL_PATH="$helics_dir/install"
            -DBUILD_TESTING=ON
            -DGRIDDYN_BUILD_TESTS=ON
        )
    fi
    echo "====Configure CMake===="
    mkdir build && cd build || exit
    cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ \
        -DGRIDDYN_BUILD_CXX_SHARED_LIBRARY=ON -DGRIDDYN_ENABLE_FMI_EXPORT=ON \
        -DGRIDDYN_ENABLE_NETWORKING_LIBRARY=ON -DGRIDDYN_ENABLE_OPTIMIZATION_LIBRARY=ON \
        -DGRIDDYN_ENABLE_TCP=ON -DGRIDDYN_ENABLE_ZMQ=ON "${helics_args[@]}" ..
    TIDY_EXTRA_ARGS=()
    KLU_INCLUDE_DIR=$(grep '^KLU_INCLUDE_DIR:' CMakeCache.txt | cut -d= -f2- || true)
    append_include_args "$KLU_INCLUDE_DIR"
    KLU_INCLUDE_DIRS=$(grep '^KLU_INCLUDE_DIRS:' CMakeCache.txt | cut -d= -f2- || true)
    append_include_args "$KLU_INCLUDE_DIRS"
    SUITESPARSE_INCLUDE_DIRS=$(grep '^SuiteSparse_INCLUDE_DIRS:' CMakeCache.txt | cut -d= -f2- || true)
    append_include_args "$SUITESPARSE_INCLUDE_DIRS"
    cd ..
    append_include_args "${ROOT_DIR}/ThirdParty/suitesparse-cmake/SuiteSparse/KLU/Include"
    append_include_args "${ROOT_DIR}/ThirdParty/suitesparse-cmake/SuiteSparse/AMD/Include"
    append_include_args "${ROOT_DIR}/ThirdParty/suitesparse-cmake/SuiteSparse/BTF/Include"
    append_include_args "${ROOT_DIR}/ThirdParty/suitesparse-cmake/SuiteSparse/COLAMD/Include"
    append_include_args "${ROOT_DIR}/ThirdParty/suitesparse-cmake/SuiteSparse/SuiteSparse_config"
    echo "====Run clang-tidy===="
    if command -v clang-tidy >/dev/null 2>&1; then
        TIDY_CMD=(clang-tidy)
    elif [[ -x /usr/bin/clang-tidy ]]; then
        TIDY_CMD=(/usr/bin/clang-tidy)
    elif [[ -f /usr/share/clang/run-clang-tidy.py ]]; then
        TIDY_CMD=(python3 /usr/share/clang/run-clang-tidy.py)
    else
        echo "clang-tidy not found in PATH and /usr/share/clang/run-clang-tidy.py is unavailable"
        exit 2
    fi
    for line in "${source_files[@]}"; do
        echo "$line"
        source_file="${ROOT_DIR}/${line}"
        if ! file_in_compile_db "$source_file"; then
            if is_helics_file "$line"; then
                echo "error: ${line} is missing from the HELICS-enabled compilation database"
                tidyerr=1
            else
                echo "skipping ${line}: not present in compilation database"
            fi
            continue
        fi
        if "${TIDY_CMD[@]}" -p build -quiet "${TIDY_EXTRA_ARGS[@]}" "$line"; then
            rc=0
        else
            rc=$?
        fi
        echo "clang-tidy exit code: $rc"
        if [[ "$rc" != "0" ]]; then
            tidyerr=1
        fi
    done
elif ((filecount > 25)); then
    echo "Skipping clang-tidy: $filecount source files changed (limit 25)."
else
    echo "No first-party C/C++ source files changed; skipping clang-tidy."
fi
exit $tidyerr
