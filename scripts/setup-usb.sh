#!/usr/bin/env bash
# Install device access rules once; run as the normal project user.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

rules="$HOME/.local/share/dogh7-tools/lib/udev/rules.d/60-openocd.rules"
if [[ ! -f "$rules" ]]; then
    echo "Run ./scripts/setup-linux.sh as your normal user first." >&2
    exit 1
fi
command -v udevadm >/dev/null
sudo install -m 644 "$rules" /etc/udev/rules.d/60-openocd.rules
sudo install -m 644 scripts/70-dogh7-usb.rules /etc/udev/rules.d/70-dogh7-usb.rules
sudo udevadm control --reload-rules
echo "USB rules installed. Unplug and reconnect ST-Link and the board USB cable."
echo "USB access requires membership in plugdev or an active local desktop session."
