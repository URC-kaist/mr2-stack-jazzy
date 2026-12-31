"""Build the simulation from the same transmissions and calibration as the rover."""

import json
import os
import re
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import xacro
import yaml

from ament_index_python.packages import get_package_share_path
from mr2_rover_description.models import controller_files, model_directory


def simulation_controllers(year, *, arm=False):
    """The legacy arm can be mounted on either training chassis."""
    files = controller_files(year)
    if arm:
        files.append(str(model_directory("2026") / "controllers/arm.yaml"))
    files.append(str(get_package_share_path("mr2_simulation") / year / "overrides.yaml"))
    return files


def validate_link(iface):
    if not re.fullmatch(r"vcan[0-9]{1,10}", iface):
        raise ValueError("Expected vcanN training bus")
    data = json.loads(subprocess.check_output(["ip", "-j", "-d", "link", "show", "dev", iface]))[0]
    if data.get("linkinfo", {}).get("info_kind") != "vcan" or "UP" not in data["flags"]:
        raise ValueError("Expected an active virtual CAN link")


def description(mode, iface="", camera_config="", arm="none", year="2027"):
    if arm not in ("legacy", "none", "2027") or (arm == "2027" and year != "2027"):
        raise ValueError(arm)
    if mode not in ("direct", "vcan"):
        raise ValueError(mode)
    if mode == "vcan":
        validate_link(iface)
    model_directory(year)  # Validate generation and geometry before resolving the overlay.
    folder = get_package_share_path("mr2_simulation") / year
    xml = xacro.process_file(
        str(folder / "rover.urdf.xacro"),
        mappings={
            "training": "true",
            "enable_autonomous_module": "false",
            "enable_manipulator_module": "true" if year == "2026" and arm == "legacy" else "false",
            "training_arm": arm,
            "camera_config": camera_config,
            "training_bus": iface if mode == "vcan" else "",
        },
    ).toxml()
    if arm == "2027":
        # Provisional simulation servo capacity, including gravity at full reach.
        robot = ET.fromstring(xml)
        efforts = yaml.safe_load((folder / "motors.yaml").read_text())["arm_effort_nm"]
        for name in ("J2", "J3"):
            robot.find(f"./joint[@name='{name}']/limit").set("effort", str(efforts[name]))
        xml = ET.tostring(robot, encoding="unicode")
    if mode == "direct":
        return xml

    root = ET.fromstring(xml)
    old = root.find(".//plugin[@filename='gz_ros2_control-system']")
    gazebo = next(g for g in root.findall("gazebo") if old in g)
    gazebo.remove(old)
    system = ET.SubElement(
        gazebo, "plugin", filename="mr2_can_sim", name="mr2_rover_gazebo::CanSystem"
    )
    ET.SubElement(system, "interface").text = iface
    if year == "2026":
        ET.SubElement(system, "output_actuators").text = "true"
    sim, can = root.findall("ros2_control")
    root.remove(sim)
    if arm == "legacy":
        ET.SubElement(system, "legacy_arm").text = "true"
    if arm != "none":
        # Both collision models need actual rocker angles on vcan.
        passive = ET.SubElement(
            gazebo,
            "plugin",
            filename="gz-sim-joint-state-publisher-system",
            name="gz::sim::systems::JointStatePublisher",
        )
        ET.SubElement(passive, "topic").text = "/new_rover/passive_joints"
        for side in ("left", "right"):
            ET.SubElement(passive, "joint_name").text = f"{side}_rocker_joint"
    for joint in can.findall("joint"):
        name = joint.get("name")
        if arm == "legacy" and name.startswith("arm_"):
            continue  # ArmBus decodes the AK and OutputActuator protocols.
        motor = ET.SubElement(system, "motor")
        ET.SubElement(motor, "joint").text = name
        source = sim.find(f"joint[@name='{name}']")
        for p in source.findall("param") + joint.findall("param"):
            if p.get("name") not in ("device_plugin", "actuator", "can_iface"):
                ET.SubElement(motor, p.get("name")).text = p.text
        if year == "2026":
            limit = root.find(f"joint[@name='{name}']/limit")
            ET.SubElement(motor, "speed").text = limit.get("velocity")
        ratio = can.find(f"transmission/joint[@name='{name}']/mechanical_reduction")
        if abs(float(ratio.text)) != 1:
            raise ValueError("Training expects unit output-shaft ratios")
        ET.SubElement(motor, "direction").text = ratio.text
    return ET.tostring(root, encoding="unicode")


def wait_for_motors(iface, year="2027"):
    """Wait for Gazebo to create its CAN socket before the first Device handshake."""
    validate_link(iface)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.bind((iface,))
        bus.settimeout(0.1)
        end = time.monotonic() + 40
        while time.monotonic() < end:
            if year == "2027":
                bus.send(struct.pack("=IB3x8s", 0x103, 1, b"\xae"))
            try:
                address, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                if year == "2026" and address == 0x5F3 and size == 8 and data[0] == 0xFB:
                    return
                if year == "2027" and address == 3 and size == 8 and data[0] == 0xAE:
                    return
            except TimeoutError:
                continue
    raise TimeoutError("Gazebo motor initialization timed out")


if __name__ == "__main__":
    wait_for_motors(sys.argv[1], sys.argv[2])
    os.execv(sys.argv[3], sys.argv[3:])
