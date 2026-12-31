#!/usr/bin/env bash
# Preserve existing links and refuse physical CAN, even if renamed.
set -euo pipefail
iface=${1:-vcan0}
[[ "$iface" =~ ^vcan[0-9]{1,10}$ && $# -le 1 ]] || { echo "Usage: $0 [vcanN]" >&2; exit 2; }
admin=()
if (( EUID != 0 )); then admin=(sudo); fi
if ! ip link show dev "$iface" &>/dev/null; then
  "${admin[@]}" ip link add dev "$iface" type vcan
fi
info=$(ip -details -json link show dev "$iface")
python3 -c 'import sys,json
if json.load(sys.stdin)[0].get("linkinfo",{}).get("info_kind") != "vcan":
    sys.exit("Refusing non-vcan device")' <<< "$info"
if ! python3 -c 'import sys,json; sys.exit("UP" not in json.load(sys.stdin)[0]["flags"])' <<< "$info"; then
  "${admin[@]}" ip link set dev "$iface" up
fi
ip -details link show dev "$iface"
