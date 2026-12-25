#!/usr/bin/env bash
# Run once on the rig computer (LattePanda, Ubuntu 24.04) as lunarteam:
# Bluetooth and the node of hil-bluetooth.service then start at every boot.
# The node runs from this checkout. The other nodes are not touched, a running
# goal goes on.
#   tools/bluetooth_setup.sh
set -euo pipefail
[ "$(id -u)" != 0 ] || { echo "run without sudo, it asks for it" >&2; exit 1; }
package=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
unit=$package/systemd/hil-bluetooth.service
python=$(sed -n 's/^ExecStart=\([^ ]*\).*/\1/p' "$unit")

sudo apt-get install -y bluez rfkill
"$python" -m pip install "$(grep '^dbus-fast==' "$package/requirements.txt")"
sed "s|^WorkingDirectory=.*|WorkingDirectory=$package|" "$unit" |
  sudo tee /etc/systemd/system/hil-bluetooth.service > /dev/null
sudo systemctl daemon-reload
sudo systemctl enable --now bluetooth
sudo systemctl enable hil-bluetooth
sudo systemctl restart hil-bluetooth
sleep 5
systemctl --no-pager --lines=5 status hil-bluetooth
