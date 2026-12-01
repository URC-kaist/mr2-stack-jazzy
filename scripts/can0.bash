#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: scripts/can0.bash [IFACE] [--check] [--force]

Configure classic CAN for the new rover (default: can0, 1000000 bit/s).
CAN_BITRATE overrides the bitrate for a different hardware configuration.
--check only inspects the interface; it never runs sudo or changes the bus.
An already-UP interface at the requested bitrate is left running.
--force permits taking an UP interface down to change its bitrate or recover
BUS-OFF. Stop the rover controllers before using --force.
The adapter's driver must already have created the interface; this script
works with both onboard CAN and USB-CAN without assuming the mttcan driver.
EOF
}

iface="can0"
bitrate="${CAN_BITRATE:-1000000}"
check=0
force=0
iface_set=0
for arg in "$@"; do
  case "$arg" in
    --check) check=1 ;;
    --force) force=1 ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown option: $arg" >&2; exit 2 ;;
    *)
      (( iface_set == 0 )) || { usage >&2; exit 2; }
      iface="$arg"; iface_set=1 ;;
  esac
done
[[ "$bitrate" =~ ^[1-9][0-9]*$ ]] || { echo "Invalid CAN_BITRATE: $bitrate" >&2; exit 2; }

info="$(ip -details -json link show dev "$iface")"
read -r kind up current state < <(python3 -c '
import json, sys
d = json.load(sys.stdin)[0]
link = d.get("linkinfo", {})
data = link.get("info_data", {})
print(link.get("info_kind", "unknown"), int("UP" in d.get("flags", [])),
      data.get("bittiming", {}).get("bitrate", 0), data.get("state", "unknown"))
' <<<"$info")
[[ "$kind" == can ]] || { echo "$iface is $kind, not a physical CAN interface." >&2; exit 1; }
if (( up )) && [[ "$current" == "$bitrate" && "$state" != BUS-OFF && "$state" != STOPPED ]]; then
  ip -details link show dev "$iface"
  exit 0
fi
if (( check )); then
  echo "$iface: UP=$up bitrate=$current state=$state; expected UP at $bitrate bit/s." >&2
  exit 1
fi
if (( up && !force )); then
  echo "$iface is UP at $current bit/s ($state); use --force after stopping controllers." >&2
  exit 1
fi
as_root() {
  if (( EUID == 0 )); then "$@"; else sudo "$@"; fi
}
if (( up )); then as_root ip link set dev "$iface" down; fi
as_root ip link set dev "$iface" type can bitrate "$bitrate" restart-ms 10
as_root ip link set dev "$iface" up
ip -details link show dev "$iface"
