#!/usr/bin/env bash
# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

set -euo pipefail

version=$1
sha256=$2
destination=$3
# Azure can supply a drive path with mixed slashes to Git Bash.
if command -v cygpath >/dev/null 2>&1; then
    destination=$(cygpath -u -- "$destination")
fi

directory="boost_${version//./_}"
archive=$(mktemp)
trap 'rm -f "$archive"' EXIT

curl --fail --silent --show-error --location --retry 3 --output "$archive" \
    "https://archives.boost.io/release/$version/source/$directory.tar.gz"
checksum=$(cmake -E sha256sum "$archive")
if [[ ${checksum%% *} != "$sha256" ]]; then
    echo "Boost $version archive failed SHA-256 verification" >&2
    exit 1
fi

mkdir -p "$destination"
# Let Bash handle the destination path and give tar the archive on stdin.
(
    cd -- "$destination"
    tar -xzf - --strip-components=1 "$directory/boost"
) <"$archive"
