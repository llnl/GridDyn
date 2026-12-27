#!/usr/bin/env bash
# Copyright (c) 2019-2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause


localdir=$(pwd)
#change to wherever boost was downloaded
cd ~/boost_1_66_0/ || exit

#add mpi if building with mpi
./bootstrap.sh --with-toolset=clang --prefix="$localdir/boost" --with-libraries=test

# change to "-std=c++1z" to build with C++17
./b2 install -j4 --prefix="$localdir/boost" --build-dir="$localdir/buildboost" toolset=clang variant=release link=static link=shared cxxflags="-std=c++14 -stdlib=libc++ -fPIC" linkflags="-stdlib=libc++ -fPIC" threading=multi address-model=64

cd "$localdir" || exit
