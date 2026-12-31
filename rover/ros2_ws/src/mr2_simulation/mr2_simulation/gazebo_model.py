# Copyright 2026 URC-kaist
# SPDX-License-Identifier: MIT

"""Keep ROS mimic tracking while preparing the rover for Gazebo Harmonic/DART.

The original URDF remains the robot_description used by ros2_control and
robot_state_publisher. Only the generated Gazebo SDF omits the rocker's native
mimic constraint, matching the control-based coupling used with Fortress.
"""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET


_ROCKER_JOINT = "right_rocker_joint"


def remove_native_rocker_mimic(sdf_xml):
    """Remove native axis mimic only from the rover's right rocker joint."""
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(sdf_xml, parser=parser)
    model = root.find("model")
    if model is None:
        raise ValueError("Gazebo conversion did not produce an SDF model")
    joints = [j for j in model.findall("joint")
              if j.get("name") == _ROCKER_JOINT]
    if len(joints) != 1:
        raise ValueError("Expected exactly one right_rocker_joint in Gazebo SDF")
    for axis_name in ("axis", "axis2"):
        axis = joints[0].find(axis_name)
        if axis is not None:
            for mimic in list(axis.findall("mimic")):
                axis.remove(mimic)
    return ET.tostring(root, encoding="unicode")


def write_gazebo_model(robot_description, directory):
    """Convert the unchanged ROS URDF and write the DART simulation SDF."""
    urdf = ET.fromstring(robot_description)
    joint = next((j for j in urdf.findall("joint")
                  if j.get("name") == _ROCKER_JOINT), None)
    if joint is None or joint.find("mimic") is None:
        raise ValueError("ROS robot_description must retain the rocker mimic")
    directory = Path(directory)
    urdf_path = directory / "rover.urdf"
    sdf_path = directory / "rover.sdf"
    urdf_path.write_text(robot_description, encoding="utf-8")
    conversion = subprocess.run(
        ["gz", "sdf", "-p", str(urdf_path)],
        capture_output=True, text=True, timeout=30, check=False,
    )
    if conversion.returncode:
        raise RuntimeError("Gazebo SDF conversion failed: " + conversion.stderr)
    if conversion.stderr:
        sys.stderr.write(conversion.stderr)
    sdf_path.write_text(
        remove_native_rocker_mimic(conversion.stdout), encoding="utf-8",
    )
    return sdf_path
