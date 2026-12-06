#!/usr/bin/env bash
# Build and flash DogH7 over DAP-WL-ESP (CMSIS-DAP via USB dongle or Wi-Fi USBIP).
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

openocd_bin="${OPENOCD_BIN:-}"
if [[ -z "$openocd_bin" ]]; then
    if [[ -x "$HOME/.local/share/dogh7-tools/xpack-openocd/bin/openocd" ]]; then
        openocd_bin="$HOME/.local/share/dogh7-tools/xpack-openocd/bin/openocd"
    elif [[ -x "$HOME/.local/share/dogh7-tools/bin/openocd" ]]; then
        openocd_bin="$HOME/.local/share/dogh7-tools/bin/openocd"
    elif command -v openocd >/dev/null 2>&1; then
        openocd_bin="$(command -v openocd)"
    else
        echo "Error: OpenOCD not found. Run ./scripts/setup-linux.sh first." >&2
        exit 1
    fi
fi

usage() {
    cat <<'EOF'
Usage:
  ./scripts/flash-dap.sh [Debug|Release|Echo|Motor1Calibration]
  ./scripts/flash-dap.sh --check

Options:
  --check     Test DAP-WL-ESP -> STM32H743 SWD connection without flashing
  --no-build  Flash existing build/<preset>/DogH7.elf without rebuilding first
  -h, --help  Show this help

Environment variables:
  DAP_SWD_KHZ  SWD clock in kHz (default: 1000; try 500 or 200 if Wi-Fi is noisy)
EOF
}

check_only=0
no_build=0
build_type="Debug"

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
        --check)
            check_only=1
            shift
            ;;
        --no-build)
            no_build=1
            shift
            ;;
        Debug|Release|Echo|Motor1Calibration)
            build_type="$1"
            shift
            ;;
        *)
            echo "Error: unknown argument '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

print_troubleshoot() {
    cat >&2 <<'EOF'

DAP-WL-ESP OpenOCD troubleshooting:
  1. Paired USB dongle mode: ensure the receiver dongle is plugged in and paired.
  2. Wi-Fi USBIP mode: run ./scripts/dap-connect.sh <DAP_IP> first (check with --status).
  3. Permission denied on HID/USB: run ./scripts/setup-usb.sh once, then replug/reattach.
  4. Target not found: verify STM32 power, GND, SWDIO (PA13), SWCLK (PA14) wiring.
  5. Unstable wireless link: retry with lower SWD clock, e.g.:
     DAP_SWD_KHZ=500 ./scripts/flash-dap.sh Debug
EOF
}

if [[ "$check_only" -eq 1 ]]; then
    echo "Checking DAP-WL-ESP SWD connection to STM32H743..."
    if ! "$openocd_bin" -f openocd-dap.cfg -c "init; targets; shutdown"; then
        print_troubleshoot
        exit 1
    fi
    exit 0
fi

if [[ "$no_build" -eq 0 ]]; then
    ./scripts/build.sh "$build_type"
fi

elf_path="build/${build_type}/DogH7.elf"
if [[ ! -f "$elf_path" ]]; then
    echo "Error: firmware not found at $elf_path" >&2
    exit 1
fi

echo "Flashing $elf_path via DAP-WL-ESP (openocd-dap.cfg, SWD=${DAP_SWD_KHZ:-1000} kHz)..."
if ! "$openocd_bin" -f openocd-dap.cfg -c "program {$elf_path} verify reset exit"; then
    print_troubleshoot
    exit 1
fi
