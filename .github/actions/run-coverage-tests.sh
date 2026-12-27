#!/usr/bin/env bash
# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

set -euo pipefail

build_dir=$1
group=$2
shift 2
cd "$build_dir"
timing_dir=coverage-test-timings
mkdir -p "$timing_dir"

# CTest groups most GoogleTest cases by executable. Record individual results
# as they finish so a timeout does not discard the timings already collected.
GTEST_COLOR=no GTEST_PRINT_TIME=1 \
    timeout --verbose --kill-after=30s "${COVERAGE_TEST_TIMEOUT:-55m}" \
    ctest --verbose --no-tests=error \
    --output-junit "$timing_dir/$group.xml" "$@" 2>&1 |
    tee "$timing_dir/$group.log" |
    awk -v timings="$timing_dir/$group.tsv" '
        BEGIN {
            OFS = "\t"
            print "ctest_test", "gtest_test", "status", "duration_ms" > timings
            fflush(timings)
        }
        { sub(/\r$/, "") }
        /^[[:space:]]*Start [0-9]+:/ {
            number = $2
            sub(/:$/, "", number)
            name = $0
            sub(/^[[:space:]]*Start [0-9]+:[[:space:]]*/, "", name)
            tests[number] = name
        }
        /^[0-9]+: \[[[:space:]]*(OK|FAILED|SKIPPED)[[:space:]]*\].*\([0-9]+ ms\)$/ {
            number = $1
            sub(/:$/, "", number)
            duration = $(NF - 1)
            sub(/^\(/, "", duration)
            name = $5
            sub(/,$/, "", name)
            print tests[number], name, $3, duration > timings
            fflush(timings)
        }
        # Keep progress and timing lines in the Actions console. The artifact
        # contains the full output, including diagnostics from failed tests.
        !/^[0-9]+: / || /^[0-9]+: \[[[:space:]]*(RUN|OK|FAILED|SKIPPED)[[:space:]]*\]/ {
            print
            fflush()
        }
    '
