"""Run the rover Servo router on the same assembled model as Gazebo."""

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def training_servo(urdf):
    config = Path(get_package_share_directory("mr2_moveit")) / "config"
    model = ET.fromstring(urdf)
    semantic = ET.parse(config / "training.srdf").getroot()
    semantic.set("name", model.get("name"))
    if model.find("link[@name='arm_pedestal']") is None:
        for pair in semantic.findall("disable_collisions"):
            if "arm_pedestal" in (pair.get("link1"), pair.get("link2")):
                semantic.remove(pair)
    settings = yaml.safe_load((config / "servo.yaml").read_text())
    return [
        Node(
            package="moveit_servo",
            executable="servo_node",
            name="moveit_servo",
            parameters=[
                {
                    "robot_description": ParameterValue(urdf, value_type=str),
                    "robot_description_semantic": ParameterValue(
                        ET.tostring(semantic, encoding="unicode"), value_type=str
                    ),
                    "robot_description_kinematics": yaml.safe_load(
                        (config / "kinematics.yaml").read_text()
                    ),
                    "robot_description_planning": yaml.safe_load(
                        (config / "joint_limits.yaml").read_text()
                    ),
                    "moveit_servo": settings,
                    "use_sim_time": True,
                }
            ],
            output="screen",
        ),
        Node(
            package="mr2_moveit",
            executable="servo_command_router.py",
            parameters=[
                {
                    "incoming_command_timeout": settings["incoming_command_timeout"],
                    "use_sim_time": True,
                }
            ],
            remappings=[
                ("twist_commands", "/moveit_servo/delta_twist_cmds"),
                ("joint_commands", "/moveit_servo/delta_joint_cmds"),
                ("servo_twist", "/moveit_servo/internal/delta_twist_cmds"),
                ("servo_joint", "/moveit_servo/internal/delta_joint_cmds"),
                ("switch_command_type", "/moveit_servo/switch_command_type"),
            ],
            output="screen",
        ),
    ]
