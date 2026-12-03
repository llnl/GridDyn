#!/usr/bin/env bash
set -euo pipefail

version=$1
sha256=$2
destination=$3
# Azure passes a Windows path, but Git Bash's tar expects an MSYS path for -C.
if [[ $OSTYPE == msys ]]; then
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
tar -xzf "$archive" -C "$destination" --strip-components=1 "$directory/boost"
