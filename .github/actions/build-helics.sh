#!/bin/bash
# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

set -euo pipefail

build_dir="$1"
c_compiler="$2"
cxx_compiler="$3"
version=3.7.1
source_sha256=f1c689a7cca1fa155adaef9c7e9a9217e3ae80afbd49d53b2e68cde37b63528f
archive="$build_dir/Helics-v${version}-source.tar.gz"

mkdir -p "$build_dir/source"
curl --fail --silent --show-error --location --retry 3 \
    --output "$archive" \
    "https://github.com/GMLC-TDC/HELICS/releases/download/v${version}/${archive##*/}"
printf '%s  %s\n' "$source_sha256" "$archive" | sha256sum -c
tar -xzf "$archive" -C "$build_dir/source"

# Keep HELICS's bundled C++ dependencies, including CLI11, private to its shared library.
cmake -S "$build_dir/source" -B "$build_dir/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER="$c_compiler" \
    -DCMAKE_CXX_COMPILER="$cxx_compiler" \
    -DCMAKE_CXX_VISIBILITY_PRESET=hidden \
    -DCMAKE_VISIBILITY_INLINES_HIDDEN=ON \
    -DCMAKE_INSTALL_PREFIX="$build_dir/install" \
    -DBUILD_TESTING=OFF \
    -DHELICS_DISABLE_GIT_OPERATIONS=ON \
    -DHELICS_DISABLE_VCPKG=ON \
    -DHELICS_BUILD_CXX_SHARED_LIB=ON \
    -DHELICS_DISABLE_C_SHARED_LIB=ON \
    -DHELICS_BUILD_APP_LIBRARY=OFF
cmake --build "$build_dir/build" --parallel
cmake --install "$build_dir/build"
