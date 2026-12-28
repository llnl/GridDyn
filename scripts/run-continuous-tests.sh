#!/bin/bash
# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd "${SCRIPT_DIR}/.." && pwd)

ctest --test-dir "${REPO_ROOT}/build" --output-on-failure --no-tests=error -L Continuous
