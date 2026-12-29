#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

SIM_PYTHON="/home/acheng/.local/share/dogh7-tools/sim-venv/bin/python"
if [[ ! -x "$SIM_PYTHON" ]]; then
    SIM_PYTHON="python3"
fi

exec "$SIM_PYTHON" tools/mujoco_dogh7.py "$@"
