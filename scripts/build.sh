#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

build_type="${1:-Debug}"
case "$build_type" in
    Debug|Release|Echo|Motor1Calibration) ;;
    *) echo "Usage: $0 [Debug|Release|Echo|Motor1Calibration]" >&2; exit 2 ;;
esac
echo "Firmware preset: $build_type"

# CMake caches contain absolute paths and cannot be moved from Windows.
# Preserve the previous build instead of deleting its contents.
cache="build/$build_type/CMakeCache.txt"
if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD" "$cache"; then
    backup="build/${build_type}.backup.$(date +%Y%m%d-%H%M%S).$$"
    mv -- "build/$build_type" "$backup"
    echo "Previous build directory saved to $backup"
fi

cmake --preset "$build_type"
cmake --build --preset "$build_type" --parallel
