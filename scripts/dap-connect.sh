#!/usr/bin/env bash
# Attach / inspect / detach a Wi-Fi DAP-WL-ESP probe over Linux USBIP.
# Note: If your DAP-WL-ESP uses a paired USB receiver dongle plugged directly
# into the PC, you do NOT need this script—run ./scripts/flash-dap.sh directly.
set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  ./scripts/dap-connect.sh <host_or_ip> [busid]   Attach remote Wi-Fi DAP via USBIP
  ./scripts/dap-connect.sh --list <host_or_ip>    List exported USBIP devices on remote DAP
  ./scripts/dap-connect.sh --status               Show attached USBIP ports & CMSIS-DAP USB devices
  ./scripts/dap-connect.sh --detach               Detach all currently attached USBIP devices
  ./scripts/dap-connect.sh --help                 Show this help

Examples:
  ./scripts/dap-connect.sh dap.local
  ./scripts/dap-connect.sh 192.168.189.100
  ./scripts/dap-connect.sh 192.168.189.100 1-1
EOF
}

require_usbip() {
    if ! command -v usbip >/dev/null 2>&1; then
        echo "Error: 'usbip' command not found. Install linux-tools-generic / usbip first." >&2
        exit 1
    fi
}

ensure_vhci_hcd() {
    if ! lsmod | grep -q '^vhci_hcd\b'; then
        echo "Loading Linux USBIP client kernel module (vhci-hcd)..."
        sudo modprobe vhci-hcd
    fi
}

show_status() {
    echo "=== USBIP attached ports ==="
    if lsmod | grep -q '^vhci_hcd\b'; then
        usbip port || true
    else
        echo "(vhci-hcd kernel module is not loaded yet)"
    fi
    echo
    echo "=== Local USB DAP / CMSIS-DAP devices ==="
    if command -v lsusb >/dev/null 2>&1; then
        lsusb | grep -Ei 'cmsis-?dap|daplink|\bdap\b|faed:4870|0d28:0204|c251:f001|espressif|303a:' || echo "(none detected in lsusb)"
    fi
}

detach_all() {
    if ! lsmod | grep -q '^vhci_hcd\b'; then
        echo "vhci-hcd is not loaded; nothing to detach."
        return 0
    fi
    mapfile -t ports < <(usbip port 2>/dev/null | sed -n 's/^Port \([0-9][0-9]*\):.*/\1/p')
    if [[ ${#ports[@]} -eq 0 ]]; then
        echo "No active USBIP ports to detach."
        return 0
    fi
    for p in "${ports[@]}"; do
        echo "Detaching USBIP port $p..."
        sudo usbip detach -p "$p"
    done
    echo "Detached ${#ports[@]} USBIP port(s)."
}

if [[ $# -eq 0 ]]; then
    usage
    exit 2
fi

case "$1" in
    -h|--help)
        usage
        exit 0
        ;;
    --status)
        require_usbip
        show_status
        exit 0
        ;;
    --detach)
        require_usbip
        detach_all
        exit 0
        ;;
    --list)
        require_usbip
        host="${2:-}"
        if [[ -z "$host" ]]; then
            echo "Error: missing <host_or_ip> after --list." >&2
            exit 2
        fi
        usbip list -r "$host"
        exit 0
        ;;
esac

require_usbip

host="$1"
busid="${2:-}"

ensure_vhci_hcd

echo "Querying exported USBIP devices on $host ..."
if ! list_output="$(usbip list -r "$host" 2>&1)"; then
    echo "$list_output" >&2
    cat >&2 <<EOF

Failed to query USBIP server at '$host'. Check:
  1. DAP-WL-ESP is powered on and connected to the same Wi-Fi LAN as this PC.
  2. You can reach it with: ping -c 2 $host
  3. If your DAP-WL-ESP firmware uses a paired USB receiver dongle instead of Wi-Fi USBIP,
     plug the dongle into USB and run ./scripts/flash-dap.sh directly.
  4. If your probe only supports elaphureLink/TCP (no USBIP port 3240), OpenOCD 0.11.0
     needs a newer OpenOCD build with 'cmsis-dap backend tcp'.
EOF
    exit 1
fi

echo "$list_output"

if [[ -z "$busid" ]]; then
    busid="$(printf '%s\n' "$list_output" | sed -n 's/^[[:space:]]*\([0-9][0-9.-]*\):.*/\1/p' | head -n 1)"
    if [[ -z "$busid" ]]; then
        busid="1-1"
    fi
    echo "Auto-selected busid: $busid"
fi

echo "Attaching $host (busid $busid)..."
sudo usbip attach -r "$host" -b "$busid"
sleep 1
echo
show_status
echo
echo "Ready! Now verify or flash with:"
echo "  ./scripts/flash-dap.sh --check"
echo "  ./scripts/flash-dap.sh Debug"
