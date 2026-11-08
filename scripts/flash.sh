#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

build_type="${1:-Debug}"
./scripts/build.sh "$build_type"
cmake --build --preset "$build_type" --target flash
