#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 - "$script_dir" "$@" <<'PY'
"""Measure GIM mounting zeros without changing the motor's native origin."""
import argparse
import copy
import datetime
import math
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time

sys.path.insert(0, sys.argv.pop(1))
from check_hardware_health import (
    DEFAULT_MOTOR_CONFIG, MotorCAN, STEERING, check_can_interface,
    calibration_path, load_motor_config, motor_number, read_device_yaml,
)


def replace_zeros(text, config, zeros):
    """Change only zero_offset_rad scalars; preserve comments and other settings."""
    import yaml
    expected = copy.deepcopy(config)
    for key, value in zeros.items():
        section = re.compile(r"(^  " + re.escape(key) + r":[^\n]*\n)(.*?)(?=^\S|^  \S|\Z)", re.M | re.S)
        matches = list(section.finditer(text))
        if len(matches) != 1:
            raise ValueError(f"{key}: expected one two-space-indented device block")
        match = matches[0]
        block = match.group(2)
        pattern = re.compile(r"^(    zero_offset_rad:)[^#\n]*(#[^\n]*)?$", re.M)
        replacement = lambda m: f"{m[1]} {value:.17g}" + (f"  {m[2]}" if m[2] else "")
        block, count = pattern.subn(replacement, block)
        if count != 1:
            raise ValueError(f"{key}: expected exactly one zero_offset_rad scalar")
        text = text[:match.start(2)] + block + text[match.end(2):]
        expected["devices"][key]["zero_offset_rad"] = value
    if yaml.safe_load(text) != expected:
        raise ValueError("YAML verification failed: unrelated settings would change")
    return text


def write_config(path, original, updated):
    if path.read_text() != original:
        raise ValueError("Configuration changed during measurement; rerun before writing")
    state = Path(os.environ.get("XDG_STATE_HOME", str(Path.home() / ".local/state")))
    backup_dir = state / "mr2/steering-zero"
    backup_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S")
    backup = backup_dir / f"{path.name}.{stamp}-{time.time_ns()}.bak"
    shutil.copy2(path, backup)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, prefix=".steering-zero-", delete=False) as handle:
            temporary = Path(handle.name)
            os.fchmod(handle.fileno(), path.stat().st_mode & 0o777)
            handle.write(updated)
            handle.flush()
            os.fsync(handle.fileno())
        if path.read_text() != original:
            raise ValueError("Configuration changed before replacement; nothing written")
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return backup


def main():
    parser = argparse.ArgumentParser(
        prog="scripts/zero_steering.bash",
        description="Read GIM straight-ahead mounting zeros; preview by default, write YAML with --yes.",
        epilog="Stop ROS controllers, disable motors, and physically align the selected wheels straight ahead. "
               "The script verifies disabled/fault-free/stationary feedback, not physical alignment. "
               "It never disables a motor, clears faults, resets its native origin or saves motor NV settings. "
               "Confirm zero reuse after a power cycle before driving.",
    )
    parser.add_argument("-i", "--iface", default="can0", help="already configured 1 Mbps interface")
    parser.add_argument("-n", "--node", type=int, choices=tuple(STEERING), action="append",
                        help="1=FR, 2=RR, 3=FL, 4=RL; repeat as needed, default all four")
    parser.add_argument("--config", "--motor-config", type=Path, default=DEFAULT_MOTOR_CONFIG,
                        help="source devices.yaml (or a legacy standalone motor YAML)")
    parser.add_argument("--timeout", type=float, default=0.3, help="per-query timeout in seconds (0, 10]")
    parser.add_argument("--yes", action="store_true", help="confirm straight alignment and write selected YAML zeros")
    parser.add_argument("--dry-run", action="store_true", help="print the plan without opening CAN or changing files")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 10:
        parser.error("--timeout must be in (0, 10] seconds")
    path = args.config.resolve()
    device_text, config = load_motor_config(path)
    target = calibration_path(path, config)
    original, calibration = read_device_yaml(target)
    nodes = list(dict.fromkeys(args.node or STEERING))
    scales = {node: motor_number(config["devices"].get(STEERING[node], {}),
                                 "position_counts_per_output_turn", positive=True) for node in nodes}
    reductions = {node: motor_number(config["devices"][STEERING[node]],
                                     "speed_feedback_reduction", positive=True) for node in nodes}
    print(f"Configuration: {path}")
    print(f"Calibration: {target}")
    print("Mounting zero: A3 signed count * 2*pi / position_counts_per_output_turn")
    if args.dry_run:
        for node in nodes:
            print(f"GIM {node} {STEERING[node]}: read AE/A3/A2; {scales[node]:g} count/output turn")
        print("Dry run: no CAN traffic, no file changes. Actual counts are required for zero values.")
        return 0
    interface = check_can_interface(args.iface)
    print(f"[{interface.status}] {interface.detail}")
    if interface.status == "FAIL":
        return 1

    def stationary_status(bus, node):
        status = bus.gim_read(node, 0xAE)
        if status[6] != 0 or status[7] != 0:
            raise ValueError(f"GIM {node}: requires disabled mode=0 and fault=0; got mode={status[6]}, fault=0x{status[7]:02X}")
        speed = int.from_bytes(bus.gim_read(node, 0xA2)[1:5], "little", signed=True)
        if abs(speed * math.tau / (6000 * reductions[node])) > 0.01:
            raise ValueError(f"GIM {node}: motor is moving; no zero will be written")

    samples = {node: [] for node in nodes}
    with MotorCAN(args.iface, args.timeout) as bus:
        for _ in range(3):
            for node in nodes:
                stationary_status(bus, node)
                count = int.from_bytes(bus.gim_read(node, 0xA3)[3:7], "little", signed=True)
                samples[node].append(count)
            time.sleep(0.1)
        for node in nodes:
            stationary_status(bus, node)
            if max(samples[node]) - min(samples[node]) > 8:
                raise ValueError(f"GIM {node}: unstable position {samples[node]}; no zero will be written")

    zeros = {}
    for node in nodes:
        key = STEERING[node]
        zeros[key] = samples[node][-1] * math.tau / scales[node]
        print(f"{key} (ID {node}): A3={samples[node]}, previous={config['devices'][key].get('zero_offset_rad')}")
        print(f"  zero_offset_rad: {zeros[key]:.17g}")
    updated = replace_zeros(original, calibration, zeros)
    if not args.yes:
        print("Preview only. After confirming the wheels are straight, rerun with --yes to update YAML.")
        return 0
    if path.read_text() != device_text:
        raise ValueError("Device configuration changed during calibration")
    backup = write_config(target, original, updated)
    print(f"Updated selected mounting zeros in {target}")
    print(f"Previous YAML backup: {backup}")
    print("Restart ROS with this exact configuration (avoid an older installed copy):")
    print(f"  ros2 launch mr2_launch new_rover.launch.py motor_config:={path}")
    return 0


try:
    raise SystemExit(main())
except (OSError, ValueError, ImportError) as exc:
    print(f"Zero measurement failed: {exc}", file=sys.stderr)
    raise SystemExit(1)
except KeyboardInterrupt:
    print("Interrupted; motor settings were not changed.", file=sys.stderr)
    raise SystemExit(130)
PY
