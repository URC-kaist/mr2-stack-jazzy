#!/usr/bin/env python3
"""
Hardware-level health check for the MR2 rover.

This script intentionally does not use ROS. It checks:
  - two u-blox GPS USB devices
  - one XBee USB serial adapter
  - five V4L2 camera symlinks
  - one RealSense device
  - four GIM steering motors and four RS06 drive motors
  - two battery monitor CAN status streams
  - optional module-specific hardware

CAN must already be UP at 1 Mbps. Motor queries are read-only: no motor
enable/stop, mode change, target, fault clear, calibration or NV save is sent.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import socket
import stat
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
CAMERAS = ("videoTOP", "videoLEFT", "videoRIGHT", "videoFR", "videoFL")
AUTONOMOUS_CAMERAS = ("videoFRONT",)
MANIPULATOR_CAMERAS = ("videoGRIPPER", "videoARM")
REALSENSE_VIDEO = "videoRGBD"
XBEE_DEVICE = "ttyXBEE"
CAN_IFACE = "can0"
BATTERY_DURATION_SEC = 12.0
AK_DURATION_SEC = 5.0
AK_MOTOR_IDS = (101, 102, 103, 104, 105, 106)
UBLOX_VENDOR = "1546"
UBLOX_PRODUCT = "01a9"
XBEE_VENDOR = "0403"
XBEE_PRODUCT = "6015"
XBEE_SERIAL = "D30JZD4O"
REALSENSE_VENDOR = "8086"
REALSENSE_PRODUCT = "0b3a"


@dataclass
class CheckResult:
    name: str
    status: str
    detail: str


STATUS_COLORS = {
    "OK": "\033[32m",
    "WARN": "\033[33m",
    "FAIL": "\033[31m",
}
RESET_COLOR = "\033[0m"


def run(
    argv: list[str],
    *,
    check: bool = False,
    timeout: float | None = None,
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        argv,
        check=check,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=timeout,
    )


def read_text(path: Path) -> str | None:
    try:
        return path.read_text(errors="replace").strip()
    except OSError:
        return None


def status_join(parts: list[str]) -> str:
    return "; ".join(part for part in parts if part)


def usb_devices(vendor: str, product: str) -> list[Path]:
    devices: list[Path] = []
    root = Path("/sys/bus/usb/devices")
    if not root.exists():
        return devices
    for child in root.iterdir():
        if not child.is_dir():
            continue
        if read_text(child / "idVendor") == vendor and read_text(child / "idProduct") == product:
            devices.append(child)
    return sorted(devices)


def usb_device_for_tty(dev_path: Path) -> Path | None:
    real = Path(os.path.realpath(dev_path))
    sysfs = Path("/sys/class/tty") / real.name
    if not sysfs.exists():
        return None
    device = (sysfs / "device").resolve()
    for parent in (device, *device.parents):
        if (parent / "idVendor").exists() and (parent / "idProduct").exists():
            return parent
    return None


def tty_nodes_for_usb_device(usb_device: Path) -> list[str]:
    nodes: list[str] = []
    for child in usb_device.rglob("tty*"):
        if child.name.startswith("tty") and (child / "dev").exists():
            dev_path = Path("/dev") / child.name
            if dev_path.exists():
                nodes.append(str(dev_path))
    return sorted(set(nodes))


def usb_summary(device: Path) -> str:
    serial = read_text(device / "serial")
    product = read_text(device / "product")
    manufacturer = read_text(device / "manufacturer")
    ttys = tty_nodes_for_usb_device(device)
    parts = [
        device.name,
        f"serial={serial}" if serial else "",
        f"product={product}" if product else "",
        f"manufacturer={manufacturer}" if manufacturer else "",
        f"tty={','.join(ttys)}" if ttys else "",
    ]
    return " ".join(part for part in parts if part)


def video_sysfs_dir(dev_path: Path) -> Path | None:
    real = Path(os.path.realpath(dev_path))
    if not real.name.startswith("video"):
        return None
    sysfs = Path("/sys/class/video4linux") / real.name
    return sysfs if sysfs.exists() else None


def usb_attrs_for_video(dev_path: Path) -> dict[str, str]:
    sysfs = video_sysfs_dir(dev_path)
    if sysfs is None:
        return {}
    device = (sysfs / "device").resolve()
    attrs: dict[str, str] = {}
    for parent in (device, *device.parents):
        vendor = read_text(parent / "idVendor")
        product = read_text(parent / "idProduct")
        if vendor and product:
            attrs["idVendor"] = vendor
            attrs["idProduct"] = product
            for key in ("serial", "product", "manufacturer"):
                value = read_text(parent / key)
                if value:
                    attrs[key] = value
            break
    return attrs


def check_v4l2_query(device: Path) -> tuple[bool | None, str]:
    if shutil.which("v4l2-ctl") is None:
        return None, "v4l2-ctl not installed"
    proc = run(["v4l2-ctl", "-d", str(device), "-D"], timeout=3.0)
    if proc.returncode == 0:
        first_line = next((line.strip() for line in proc.stdout.splitlines() if line.strip()), "")
        return True, first_line
    lines = (proc.stderr or proc.stdout).strip().splitlines()
    return False, lines[-1] if lines else f"exit code {proc.returncode}"


def check_video_device(label: str, device: Path) -> CheckResult:
    if not device.exists():
        return CheckResult(label, "FAIL", f"{device} missing")

    try:
        mode = device.stat().st_mode
    except OSError as exc:
        return CheckResult(label, "FAIL", f"{device} stat failed: {exc}")

    if not stat.S_ISCHR(mode):
        return CheckResult(label, "FAIL", f"{device} exists but is not a character device")

    real = Path(os.path.realpath(device))
    sysfs = video_sysfs_dir(device)
    name = read_text(sysfs / "name") if sysfs else None
    attrs = usb_attrs_for_video(device)
    ok, query_detail = check_v4l2_query(device)

    status = "OK"
    parts = [f"{device}->{real}", f"name={name}" if name else ""]
    if attrs:
        parts.append(f"usb={attrs.get('idVendor')}:{attrs.get('idProduct')}")
        if attrs.get("serial"):
            parts.append(f"serial={attrs['serial']}")
    if ok is False:
        status = "FAIL"
        parts.append(f"v4l2 query failed: {query_detail}")
    elif ok is True:
        parts.append(query_detail)
    else:
        parts.append(query_detail)

    return CheckResult(label, status, status_join(parts))


def check_gps() -> list[CheckResult]:
    devices = usb_devices(UBLOX_VENDOR, UBLOX_PRODUCT)
    if len(devices) < 2:
        detail = f"found {len(devices)} u-blox {UBLOX_VENDOR}:{UBLOX_PRODUCT} USB device(s)"
        if devices:
            detail += ": " + " | ".join(usb_summary(device) for device in devices)
        return [CheckResult("GPS x2", "FAIL", detail)]

    results = [
        CheckResult(
            "GPS x2",
            "OK",
            f"found {len(devices)} u-blox {UBLOX_VENDOR}:{UBLOX_PRODUCT} USB device(s)",
        )
    ]
    for index, device in enumerate(devices[:2], start=1):
        results.append(CheckResult(f"GPS {index}", "OK", usb_summary(device)))
    if len(devices) > 2:
        results.append(CheckResult("GPS extra", "WARN", f"{len(devices) - 2} extra u-blox device(s) present"))
    return results


def check_xbee(device_name: str) -> list[CheckResult]:
    dev_path = Path("/dev") / device_name
    if not dev_path.exists():
        return [CheckResult("XBee", "FAIL", f"{dev_path} missing")]

    try:
        mode = dev_path.stat().st_mode
    except OSError as exc:
        return [CheckResult("XBee", "FAIL", f"{dev_path} stat failed: {exc}")]

    if not stat.S_ISCHR(mode):
        return [CheckResult("XBee", "FAIL", f"{dev_path} exists but is not a character device")]

    real = Path(os.path.realpath(dev_path))
    usb_device = usb_device_for_tty(dev_path)
    if usb_device is None:
        return [CheckResult("XBee", "WARN", f"{dev_path}->{real}; USB parent not found")]

    vendor = read_text(usb_device / "idVendor")
    product = read_text(usb_device / "idProduct")
    serial = read_text(usb_device / "serial")
    parts = [f"{dev_path}->{real}", usb_summary(usb_device)]
    status = "OK"
    issues: list[str] = []
    if vendor != XBEE_VENDOR or product != XBEE_PRODUCT:
        status = "FAIL"
        issues.append(f"usb={vendor}:{product} expected {XBEE_VENDOR}:{XBEE_PRODUCT}")
    if serial and serial != XBEE_SERIAL:
        status = "WARN" if status == "OK" else status
        issues.append(f"serial={serial} expected {XBEE_SERIAL}")
    if issues:
        parts.append(", ".join(issues))
    return [CheckResult("XBee", status, status_join(parts))]


def check_realsense(device_name: str) -> list[CheckResult]:
    results = [check_video_device("RealSense V4L2", Path("/dev") / device_name)]
    devices = usb_devices(REALSENSE_VENDOR, REALSENSE_PRODUCT)
    if devices:
        details = " | ".join(usb_summary(device) for device in devices)
        results.append(CheckResult("RealSense USB", "OK", details))
    else:
        results.append(
            CheckResult(
                "RealSense USB",
                "FAIL",
                f"no USB device with id {REALSENSE_VENDOR}:{REALSENSE_PRODUCT}",
            )
        )

    if shutil.which("rs-enumerate-devices") is not None:
        proc = run(["rs-enumerate-devices", "-s"], timeout=5.0)
        if proc.returncode == 0:
            line = next(
                (
                    line.strip()
                    for line in proc.stdout.splitlines()
                    if line.strip() and " ERROR " not in line
                ),
                "detected by rs-enumerate-devices",
            )
            results.append(CheckResult("RealSense SDK", "OK", line))
        else:
            detail = (proc.stderr or proc.stdout).strip().splitlines()
            results.append(CheckResult("RealSense SDK", "WARN", detail[-1] if detail else "query failed"))
    return results


DEFAULT_MOTOR_CONFIG = REPO_ROOT / "rover/ros2_ws/src/mr2_rover_description/2027/hardware/devices.yaml"
STEERING = {1: "steering_fr", 2: "steering_rr", 3: "steering_fl", 4: "steering_rl"}
DRIVE = {5: "drive_fr", 6: "drive_rr", 7: "drive_fl", 8: "drive_rl"}
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_FLAGS = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_ERR_FLAG


def read_device_yaml(path: Path) -> tuple[str, dict]:
    # Import lazily: USB/camera checks and --help do not require PyYAML.
    import yaml
    text = path.read_text()
    try:
        config = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    if not isinstance(config, dict) or not isinstance(config.get("devices"), dict):
        raise ValueError(f"{path}: expected a devices mapping")
    return text, config


def calibration_path(path: Path, config: dict) -> Path:
    """Standalone legacy configurations store offsets in the device file itself."""
    if "steering_calibration" not in config:
        return path
    ref = config["steering_calibration"]
    if not isinstance(ref, str) or not ref or Path(ref).is_absolute():
        raise ValueError(f"{path}: expected a relative steering_calibration path")
    return (path.parent / ref).resolve()


def load_motor_config(path: Path) -> tuple[str, dict]:
    text, config = read_device_yaml(path)
    if "nodes" in config:
        # The diagnostic CAN filters only support this wiring.
        expected = {kind: {key.split("_")[1]: node for node, key in mapping.items()}
                    for kind, mapping in (("steering", STEERING), ("drive", DRIVE))}
        if config["nodes"] != expected:
            raise ValueError(f"{path}: CAN IDs differ from the diagnostic wiring")
    if "steering_calibration" in config:
        source = calibration_path(path, config)
        _, calibration = read_device_yaml(source)
        for key in STEERING.values():
            offset = calibration["devices"].get(key)
            device = config["devices"].get(key)
            if not isinstance(offset, dict) or "zero_offset_rad" not in offset:
                raise ValueError(f"{source}: missing offset for {key}")
            if not isinstance(device, dict) or "zero_offset_rad" in device:
                raise ValueError(f"{path}: missing device or ambiguous offset for {key}")
            device["zero_offset_rad"] = offset["zero_offset_rad"]
    return text, config


def motor_number(values: dict, key: str, *, positive: bool = False) -> float:
    if not isinstance(values, dict):
        raise ValueError("motor parameters must be a mapping")
    value = values.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number (not null)")
    if positive and value <= 0:
        raise ValueError(f"{key} must be positive")
    return float(value)


def check_can_interface(iface: str) -> CheckResult:
    """Inspect only. In particular, never call can0.bash from a health check."""
    try:
        proc = run(["ip", "-details", "-json", "link", "show", "dev", iface], timeout=3)
        if proc.returncode:
            return CheckResult("CAN interface", "FAIL", proc.stderr.strip() or f"{iface} missing")
        info = json.loads(proc.stdout)[0]
        link = info.get("linkinfo", {})
        kind, data = link.get("info_kind"), link.get("info_data", {})
        if kind not in ("can", "vcan") or "UP" not in info.get("flags", []):
            return CheckResult("CAN interface", "FAIL", f"{iface}: expected an UP CAN interface")
        if kind == "vcan":
            return CheckResult("CAN interface", "WARN", f"{iface}: virtual CAN; physical bitrate not tested")
        bitrate = data.get("bittiming", {}).get("bitrate")
        state = data.get("state", "unknown")
        status = "OK" if bitrate == 1000000 and state == "ERROR-ACTIVE" else "FAIL"
        return CheckResult("CAN interface", status,
                           f"{iface}: bitrate={bitrate}, state={state}; expected 1000000 bit/s, ERROR-ACTIVE")
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired) as exc:
        return CheckResult("CAN interface", "FAIL", str(exc))


class MotorCAN:
    """Addressed, read-only classic-CAN queries shared with zero_steering.bash.

    GIM: only A2/A3/AE and one-byte D0/D1 reads. RS06: only Type 17 reads.
    No enable, stop, position/speed target, fault clear, zero or NV-save command.
    """

    def __init__(self, iface: str, timeout: float = 0.3):
        if not math.isfinite(timeout) or not 0 < timeout <= 10:
            raise ValueError("timeout must be in (0, 10] seconds")
        self.timeout = timeout
        self.feedback: dict[tuple[int, int], tuple[float, int, bytes]] = {}
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # CAN_ERR_FLAG has special meaning in a kernel filter mask; reject
            # error frames in _receive instead of putting that bit in the mask.
            frame_mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG
            filters = [(node, frame_mask | socket.CAN_SFF_MASK) for node in STEERING]
            filters += [(socket.CAN_EFF_FLAG | kind << 24, frame_mask | 0x1F000000)
                        for kind in (2, 17)]
            self.socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                   b"".join(struct.pack("=II", *item) for item in filters))
            self.socket.settimeout(timeout)
            self.socket.bind((iface,))
        except BaseException:
            self.socket.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.socket.close()

    def _receive(self, deadline: float) -> tuple[int, bytes] | None:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        self.socket.settimeout(remaining)
        try:
            raw = self.socket.recv(CAN_FRAME.size)
        except socket.timeout:
            return None
        if len(raw) != CAN_FRAME.size:
            return None
        cid, dlc, data = CAN_FRAME.unpack(raw)
        if cid & (socket.CAN_RTR_FLAG | socket.CAN_ERR_FLAG) or dlc > 8:
            return None
        data = data[:dlc]
        if (cid & socket.CAN_EFF_FLAG and (cid >> 24 & 31) == 2 and dlc == 8
                and not data.startswith(b"\x00\xc4\x56")):
            self.feedback[(cid >> 8 & 255, cid & 255)] = (time.monotonic(), cid, data)
        return cid, data

    def _exchange(self, cid: int, data: bytes, matches) -> tuple[int, bytes]:
        # Keep the send allowlist here, not just at callers.
        if cid & socket.CAN_EFF_FLAG:
            allowed = ((cid >> 24 & 31) == 17 and (cid & 255) in DRIVE
                       and len(data) == 8 and data[2:] == bytes(6))
        else:
            allowed = (cid in {0x100 | n for n in STEERING} and len(data) == 1
                       and data[0] in (0xA2, 0xA3, 0xAE, 0xD0, 0xD1))
        if cid & (socket.CAN_RTR_FLAG | socket.CAN_ERR_FLAG) or not allowed:
            raise ValueError("Only addressed motor read queries are allowed")
        self.socket.settimeout(self.timeout)
        self.socket.send(CAN_FRAME.pack(cid, len(data), data))
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            reply = self._receive(deadline)
            if reply is not None and matches(*reply):
                return reply
        raise TimeoutError(f"no valid reply to CAN {cid & socket.CAN_EFF_MASK:08X}#{data.hex()}")

    def gim_read(self, node: int, opcode: int) -> bytes:
        length = {0xA2: 5, 0xA3: 7, 0xAE: 8, 0xD0: 5, 0xD1: 5}[opcode]
        _, data = self._exchange(0x100 | node, bytes([opcode]),
                                 lambda cid, p: cid == node and len(p) == length and p[0] == opcode)
        return data

    def rs_read(self, node: int, index: int, fmt: str = "f", host: int = 253):
        if not 0 <= host <= 255 or host == node:
            raise ValueError("invalid RS06 host_id")
        query = socket.CAN_EFF_FLAG | 17 << 24 | host << 8 | node
        reply = socket.CAN_EFF_FLAG | 17 << 24 | node << 8 | host
        cid, data = self._exchange(query, struct.pack("<H6x", index),
            lambda ident, p: (ident & ~0x00FF0000) == reply and len(p) == 8
            and int.from_bytes(p[:2], "little") == index)
        if cid & 0x00FF0000 or data[2:4] != bytes(2):
            raise ValueError(f"RS06 {node}: register 0x{index:04X} read error {(cid >> 16) & 255}")
        value = struct.unpack_from("<" + fmt, data, 4)[0]
        if not math.isfinite(value):
            raise ValueError(f"RS06 {node}: nonfinite register 0x{index:04X}")
        return value

    def listen(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self._receive(deadline)


def check_gim(bus: MotorCAN, node: int, values: dict) -> CheckResult:
    name = f"GIM {node} {STEERING[node][-2:].upper()}"
    try:
        scale = motor_number(values, "position_counts_per_output_turn", positive=True)
        reduction = motor_number(values, "speed_feedback_reduction", positive=True)
        status = bus.gim_read(node, 0xAE)
        position = int.from_bytes(bus.gim_read(node, 0xA3)[3:7], "little", signed=True)
        speed = int.from_bytes(bus.gim_read(node, 0xA2)[1:5], "little", signed=True)
        fault, mode = status[7], status[6]
        parts = [f"mode={mode}, fault=0x{fault:02X}, temperature={status[5]}C",
                 f"bus={int.from_bytes(status[1:3], 'little') / 100:.2f}V",
                 f"position={position}count ({position * math.tau / scale:.6f}rad native)",
                 f"velocity={speed * math.tau / (6000 * reduction):.6f}rad/s"]
        result = "FAIL" if fault else "OK"
        zero = values.get("zero_offset_rad")
        if zero is None:
            if result == "OK": result = "WARN"
            parts.append("mounting zero unset; ROS configuration incomplete")
        else:
            parts.append(f"steering={position * math.tau / scale - motor_number(values, 'zero_offset_rad'):.6f}rad")
        for opcode, key in ((0xD0, "profile_acceleration_deg_s2"), (0xD1, "profile_deceleration_deg_s2")):
            try:
                raw = int.from_bytes(bus.gim_read(node, opcode)[1:5], "little")
                expected = motor_number(values, key, positive=True)
                parts.append(f"{key}={raw * 0.06:g} (configured {expected:g}; applied on ROS activation)")
                if mode in (4, 6) and abs(raw * 0.06 - expected) > 0.031 and result == "OK":
                    result = "WARN"
            except (OSError, ValueError) as exc:
                if result == "OK": result = "WARN"
                parts.append(str(exc))
        return CheckResult(name, result, status_join(parts))
    except (OSError, ValueError, TypeError) as exc:
        return CheckResult(name, "FAIL", str(exc))


def check_rs06(bus: MotorCAN, node: int, values: dict) -> CheckResult:
    name = f"RS06 {node} {DRIVE[node][-2:].upper()}"
    parts: list[str] = []
    result = "OK"
    try:
        if not isinstance(values, dict):
            raise ValueError("motor parameters must be a mapping")
        host = values.get("host_id", 253)
        if isinstance(host, bool) or not isinstance(host, int):
            raise ValueError("host_id must be an integer")
        parts.append(f"run_mode={bus.rs_read(node, 0x7005, 'B', host)}")
        # Parameter reads also work when disabled and not emitting Type 2.
        for index, label, fmt, divisor in (
            (0x7019, "native_position_rad", "f", 1), (0x701C, "bus_V", "f", 1),
            (0x7018, "current_limit_A", "f", 1), (0x7022, "acceleration_rad_s2", "f", 1),
            (0x7028, "CAN_timeout_ms", "I", 20), (0x3022, "fault_status", "I", 1),
            (0x3006, "motor_NTC_C", "h", 10),
        ):
            try:
                value = bus.rs_read(node, index, fmt, host) / divisor
                parts.append(f"{label}={value:g}")
                if index == 0x3022 and value != 0:
                    result = "FAIL"
            except (OSError, ValueError) as exc:
                if result == "OK": result = "WARN"
                parts.append(str(exc))
        bus.listen(0.05)
        feedback = bus.feedback.get((node, host))
        if feedback and time.monotonic() - feedback[0] <= 0.5:
            _, cid, data = feedback
            p, v, torque, temp = struct.unpack(">HHHH", data)
            position = (2 * p / 65535 - 1) * motor_number(values, "feedback_position_half_range_rad", positive=True)
            velocity = (2 * v / 65535 - 1) * motor_number(values, "feedback_velocity_half_range_rad_s", positive=True)
            effort = (2 * torque / 65535 - 1) * motor_number(values, "feedback_torque_half_range_nm", positive=True)
            parts += [f"Type2 state={cid >> 22 & 3}, fault=0x{cid >> 16 & 63:02X}",
                      f"P={position:.6f}rad wrapped, V={velocity:.6f}rad/s, T={effort:.4f}Nm (provisional scale), temperature={temp / 10:g}C"]
            if cid >> 16 & 63: result = "FAIL"
        else:
            # Do not send stop/enable/write merely to obtain a Type-2 response.
            if result == "OK": result = "WARN"
            parts.append("parameter communication OK; no recent Type2; enabled state/PVT not verified")
        return CheckResult(name, result, status_join(parts))
    except (OSError, ValueError, TypeError) as exc:
        return CheckResult(name, "FAIL", status_join(parts + [str(exc)]))


def check_motors(iface: str, config_path: Path, timeout: float) -> list[CheckResult]:
    try:
        _, config = load_motor_config(config_path)
        with MotorCAN(iface, timeout) as bus:
            return [check_gim(bus, node, config["devices"].get(key, {})) for node, key in STEERING.items()] + [
                check_rs06(bus, node, config["devices"].get(key, {})) for node, key in DRIVE.items()]
    except (OSError, ValueError, ImportError) as exc:
        return [CheckResult("Motor inspection", "FAIL", str(exc))]


def parse_battery_status_output(output: str) -> list[CheckResult]:
    results: list[CheckResult] = []
    current_name: str | None = None
    current_lines: list[str] = []

    def flush() -> None:
        if current_name is None:
            return

        status = "OK"
        details: list[str] = []
        found_periods: set[str] = set()
        for line in current_lines:
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith(("Summary:", "Metadata:", "Cells:")):
                key, value = stripped.split(":", 1)
                found_periods.add(key)
                value = value.strip()
                if value == "no frames":
                    status = "FAIL"
                details.append(f"{key.lower()} {value}")
            elif stripped.startswith(("Pack:", "Meta:", "Cell voltages:")):
                details.append(stripped)

        missing_periods = [key for key in ("Summary", "Metadata", "Cells") if key not in found_periods]
        if missing_periods:
            status = "FAIL"
            details.append(f"missing {','.join(missing_periods).lower()}")

        results.append(CheckResult(current_name, status, status_join(details)))

    for line in output.splitlines():
        stripped = line.strip()
        if stripped in ("battery_1", "battery_2"):
            flush()
            current_name = stripped
            current_lines = []
        elif current_name is not None:
            current_lines.append(line)
    flush()

    return results


def check_battery_status(iface: str, duration: float) -> list[CheckResult]:
    script = REPO_ROOT / "scripts" / "check_battery_status.bash"
    if not script.exists():
        return [CheckResult("Battery status", "FAIL", f"{script} missing")]

    try:
        proc = subprocess.run(
            [str(script), "--iface", iface, "--duration", f"{duration:g}"],
            cwd=str(REPO_ROOT),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=duration + 5.0,
        )
    except subprocess.TimeoutExpired:
        return [CheckResult("Battery status", "FAIL", f"timed out after {duration + 5.0:g}s")]
    if proc.returncode != 0:
        detail_lines = (proc.stderr or proc.stdout).strip().splitlines()
        detail = detail_lines[-1] if detail_lines else f"exit code {proc.returncode}"
        return [CheckResult("Battery status", "FAIL", detail)]

    results = parse_battery_status_output(proc.stdout)
    if not results:
        return [CheckResult("Battery status", "FAIL", "no battery status output parsed")]
    return results


def parse_ak_actuator_status_output(output: str, expected_motors: tuple[int, ...]) -> list[CheckResult]:
    results: list[CheckResult] = []
    seen_motors: set[int] = set()
    last_result: CheckResult | None = None

    for line in output.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        match = re.match(r"^(\d+)\s+(\d+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(.+)$", stripped)
        if match:
            motor = int(match.group(1))
            if motor not in expected_motors:
                continue
            seen_motors.add(motor)
            frames = int(match.group(2))
            position = match.group(3)
            velocity = match.group(4)
            current = match.group(5)
            temp = match.group(6)
            error = match.group(7)

            status = "OK"
            issues: list[str] = []
            if frames == 0 or error == "NO_FRAMES":
                status = "FAIL"
                issues.append("no frames")
            elif not error.startswith("0 "):
                status = "FAIL"
                issues.append(f"error={error}")

            detail = (
                f"frames={frames} position={position} velocity={velocity} "
                f"current={current} temp={temp} error={error}"
            )
            if issues:
                detail += " (" + ", ".join(issues) + ")"
            last_result = CheckResult(f"AK motor {motor}", status, detail)
            results.append(last_result)
        elif last_result is not None and stripped.startswith("count="):
            last_result.detail = status_join([last_result.detail, stripped])

    for motor in expected_motors:
        if motor not in seen_motors:
            results.append(CheckResult(f"AK motor {motor}", "FAIL", "missing from status output"))

    return results


def check_ak_actuators(iface: str, duration: float, motor_ids: tuple[int, ...]) -> list[CheckResult]:
    script = REPO_ROOT / "scripts" / "check_ak_actuator_status.bash"
    if not script.exists():
        return [CheckResult("AK actuators", "FAIL", f"{script} missing")]

    argv = [str(script), "--iface", iface, "--duration", f"{duration:g}"]
    for motor in motor_ids:
        argv.extend(["--motor", str(motor)])

    try:
        proc = subprocess.run(
            argv,
            cwd=str(REPO_ROOT),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=duration + 5.0,
        )
    except subprocess.TimeoutExpired:
        return [CheckResult("AK actuators", "FAIL", f"timed out after {duration + 5.0:g}s")]
    if proc.returncode != 0:
        detail_lines = (proc.stderr or proc.stdout).strip().splitlines()
        detail = detail_lines[-1] if detail_lines else f"exit code {proc.returncode}"
        return [CheckResult("AK actuators", "FAIL", detail)]

    results = parse_ak_actuator_status_output(proc.stdout, motor_ids)
    if not results:
        return [CheckResult("AK actuators", "FAIL", "no AK status output parsed")]
    return results


def print_results(title: str, results: list[CheckResult]) -> None:
    print(f"\n{title}")
    print("-" * len(title))
    for result in results:
        print(f"{color_status(result.status)} {result.name:<18} {result.detail}")


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run hardware-level health checks for the MR2 rover.",
    )
    parser.add_argument(
        "--science-module",
        action="store_true",
        help="run science module configuration-specific checks",
    )
    parser.add_argument(
        "--manipulator-module",
        action="store_true",
        help="run manipulator module configuration-specific checks",
    )
    parser.add_argument(
        "--autonomous-module",
        action="store_true",
        help="run autonomous module configuration-specific checks",
    )
    parser.add_argument("-i", "--iface", default=CAN_IFACE, help="already configured CAN interface (1 Mbps)")
    parser.add_argument("--motor-config", type=Path, default=DEFAULT_MOTOR_CONFIG,
                        help="same devices.yaml passed to the rover launch")
    parser.add_argument("--timeout", type=float, default=0.3, help="per-query timeout in seconds (0, 10]")
    parser.add_argument("--motors-only", action="store_true", help="skip cameras, GPS, battery and optional modules")
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 10:
        parser.error("--timeout must be in (0, 10] seconds")
    return args


def check_autonomous_module() -> list[CheckResult]:
    return [
        check_video_device(camera_name, Path("/dev") / camera_name)
        for camera_name in AUTONOMOUS_CAMERAS
    ]


def check_manipulator_module(can_ready: bool, iface: str) -> list[CheckResult]:
    results = [
        check_video_device(camera_name, Path("/dev") / camera_name)
        for camera_name in MANIPULATOR_CAMERAS
    ]
    if can_ready:
        results.extend(check_ak_actuators(iface, AK_DURATION_SEC, AK_MOTOR_IDS))
    else:
        results.append(CheckResult("AK actuators", "FAIL", "skipped because CAN interface check failed"))
    return results


def color_enabled() -> bool:
    return sys.stdout.isatty() and os.environ.get("NO_COLOR") is None


def color_status(status: str) -> str:
    marker = f"[{status:4}]"
    if not color_enabled():
        return marker
    color = STATUS_COLORS.get(status)
    return f"{color}{marker}{RESET_COLOR}" if color else marker


def color_summary_label(label: str) -> str:
    if not color_enabled():
        return label
    color = STATUS_COLORS.get(label)
    return f"{color}{label}{RESET_COLOR}" if color else label


def main(argv: list[str] | None = None) -> int:
    raw_args = sys.argv[1:] if argv is None else argv
    args = parse_args(raw_args)

    all_results: list[CheckResult] = []
    can_interface_result = check_can_interface(args.iface)
    motor_results = [can_interface_result]
    if can_interface_result.status != "FAIL":
        motor_results.extend(check_motors(args.iface, args.motor_config, args.timeout))
    all_results.extend(motor_results)
    print(f"Motor configuration: {args.motor_config}")
    print_results("CAN / GIM / RS06 (read-only)", motor_results)
    if args.motors_only:
        return print_summary(all_results)

    gps_results = check_gps()
    all_results.extend(gps_results)
    print_results("GPS", gps_results)

    xbee_results = check_xbee(XBEE_DEVICE)
    all_results.extend(xbee_results)
    print_results("XBee", xbee_results)

    camera_results = [
        check_video_device(camera_name, Path("/dev") / camera_name)
        for camera_name in CAMERAS
    ]
    all_results.extend(camera_results)
    print_results("Cameras", camera_results)

    realsense_results = check_realsense(REALSENSE_VIDEO)
    all_results.extend(realsense_results)
    print_results("RealSense", realsense_results)

    battery_results: list[CheckResult]
    if can_interface_result.status == "FAIL":
        battery_results = [CheckResult("Battery status", "FAIL", "skipped because CAN interface check failed")]
    else:
        battery_results = check_battery_status(args.iface, BATTERY_DURATION_SEC)
    all_results.extend(battery_results)
    print_results("Battery", battery_results)

    if args.autonomous_module:
        autonomous_results = check_autonomous_module()
        all_results.extend(autonomous_results)
        print_results("Autonomous Module", autonomous_results)

    if args.manipulator_module:
        manipulator_results = check_manipulator_module(can_interface_result.status != "FAIL", args.iface)
        all_results.extend(manipulator_results)
        print_results("Manipulator Module", manipulator_results)

    return print_summary(all_results)


def print_summary(all_results: list[CheckResult]) -> int:
    fail_count = sum(1 for result in all_results if result.status == "FAIL")
    warn_count = sum(1 for result in all_results if result.status == "WARN")
    ok_count = sum(1 for result in all_results if result.status == "OK")

    print("\nSummary")
    print("-------")
    print(
        f"{color_summary_label('OK')}={ok_count} "
        f"{color_summary_label('WARN')}={warn_count} "
        f"{color_summary_label('FAIL')}={fail_count}"
    )
    return 1 if fail_count else 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted", file=sys.stderr)
        raise SystemExit(130)
