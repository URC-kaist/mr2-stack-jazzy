"""ROS controller transport and engine-independent motor models for Lite."""

import math
from pathlib import Path
import socket
import struct
import xml.etree.ElementTree as ET

import yaml

from mr2_lite_motors import Channel, Motors
from mr2_simulation.training import simulation_controllers, validate_link


class FeedbackWatch:
    """Age only actual measurement frames, independent of CAN commands and config replies."""

    def __init__(self, year):
        self.year = year
        self.last = {}
        self.started = None

    def received(self, node, now):
        self.last[node] = now

    def stale(self, now):
        if self.started is None:
            return sorted(node for node, last in self.last.items() if now - last > .5)
        return [node for node in range(1, 9)
                if now - max(self.started, self.last.get(node, self.started)) > .5]

    def activate(self, now):
        # CanHW handshakes finish before the rover controller starts cyclic I/O.
        if self.started is None:
            self.started = now

    def check(self, now):
        if self.started is not None and (stale := self.stale(now)):
            raise RuntimeError(f"Stale virtual motor feedback from nodes {stale}")

    def poll(self, bus, now):
        for _ in range(512):
            try:
                address, size, data = struct.unpack("=IB3x8s", bus.recv(16))
            except BlockingIOError:
                break
            if self.year == "2026":
                if size == 4 and 0x401 <= address <= 0x404:
                    self.received(address - 0x400, now)
                elif size == 4 and 0x415 <= address <= 0x418:
                    self.received(address - 0x410, now)
            elif 1 <= address <= 4 and size == 7 and data[0] in (0xA3, 0xDA):
                self.received(address, now)
            elif size == 8 and address & 0x9F0000FF == 0x820000FD:
                self.received((address >> 8) & 255, now)


def _direct_parameters(root, year):
    params = {}
    if year == "2026":
        drive = yaml.safe_load(Path(simulation_controllers(year)[0]).read_text())
        limit = drive["rover_controller"]["ros__parameters"]["max_steer"]
    for joint in root.findall("ros2_control/joint"):
        name = joint.get("name")
        if not name.endswith(("_steering_joint", "_wheel_joint")):
            continue
        if year == "2026":
            velocity = root.find(f"joint[@name='{name}']/limit").get("velocity")
            params[name] = dict(node_id=0, direction=1, speed=float(velocity),
                                expected_output_max_deg=math.degrees(limit))
        else:
            params[name] = {p.get("name"): float(p.text) for p in joint.findall("param")}
    return params


def _bus_parameters(root, iface):
    system = root.find(".//plugin[@name='mr2_rover_gazebo::CanSystem']")
    if system is None or system.findtext("interface") != iface:
        raise ValueError("Expected a virtual CAN simulation model")
    params = {}
    for motor in system.findall("motor"):
        params[motor.findtext("joint")] = {
            p.tag: float(p.text) for p in motor
            if p.tag not in ("joint", "auto_arm", "command_channel", "desired_profile")
        }
    return params


class Control:
    """Bridge measured joint coordinates and motor commands once per physics step."""

    def __init__(self, session, folder, year, arm, mode, iface, model):
        if mode == "vcan":
            validate_link(iface)
        elif mode != "direct":
            raise ValueError(mode)
        root = ET.fromstring(model)
        if root.get("name") != {"2026": "rover", "2027": "new_rover"}[year]:
            raise ValueError("Chassis does not match controller year")
        self.channels = []
        self.bus = self.monitor = None
        self.elapsed = 0.
        self.torques = {}
        self.joints = [j.get("name") for j in root.findall("ros2_control/joint")]
        folder = Path(folder).resolve()
        if mode == "vcan":
            params = _bus_parameters(root, iface)
            self.feedback = FeedbackWatch(year)
        else:
            params = _direct_parameters(root, year)
            for index, system in enumerate(root.findall("ros2_control")):
                path = str(folder / f"system-{index}.shm")
                hardware = system.find("hardware")
                hardware.clear()
                ET.SubElement(hardware, "plugin").text = "mr2_lite_control/Direct"
                ET.SubElement(hardware, "param", name="channel").text = path
                names = [j.get("name") for j in system.findall("joint")]
                active = {j.get("name") for j in system.findall("joint[command_interface]")}
                self.channels.append((Channel(path), names, active))
        self.motors = Motors(year == "2027", arm == "legacy", mode == "vcan", params)

        for gazebo in root.findall("gazebo"):
            root.remove(gazebo)
        path = folder / "control.urdf"
        ET.ElementTree(root).write(path, encoding="utf-8")
        try:
            if mode == "vcan":
                self.bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.monitor = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                for bus in (self.bus, self.monitor):
                    bus.bind((iface,))
                    bus.setblocking(False)
            args = ["ros2", "launch", "mr2_lite_control", "control.launch.py",
                    f"model:={path}", f"year:={year}", f"arm:={arm}", f"mode:={mode}"]
            if mode == "vcan":
                args.append(f"iface:={iface}")
            session.start("controller", args)
        except BaseException:
            self.close()
            raise

    def activate(self):
        """Latch the first rover-controller odometry sample for the CAN watchdog."""
        if self.bus is not None:
            self.feedback.activate(self.elapsed)

    def step(self, positions, velocities, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid simulation step")
        for name in self.joints:
            if not math.isfinite(positions[name]) or not math.isfinite(velocities[name]):
                raise ValueError(f"Nonfinite measurement of {name}")
        if self.bus is not None:
            self.elapsed += dt
            commands = self.motors.advance(self.bus.fileno(), positions, velocities, dt)
            self.feedback.poll(self.monitor, self.elapsed)
            self.feedback.check(self.elapsed)
            return commands
        commands = {}
        for channel, names, active in self.channels:
            targets = channel.exchange([
                (positions[n], velocities[n], self.torques.get(n, 0.)) for n in names
            ])
            for name, target in zip(names, targets):
                if name in active:
                    commands[name] = self.motors.direct(name, target, positions[name], velocities[name], dt)
                    if name.endswith("_wheel_joint"):
                        self.torques[name] = commands[name]
        return commands

    def close(self):
        for bus in (self.monitor, self.bus):
            if bus is not None:
                bus.close()
