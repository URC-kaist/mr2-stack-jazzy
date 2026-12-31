"""Run the normal ROS control stack against a Lite world."""

from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mr2_launch.launch_common import controller_spawners, robot_state_publisher_node
from mr2_simulation.training import simulation_controllers, validate_link


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    year, arm, iface = arg("year"), arg("arm"), arg("iface")
    urdf = Path(arg("model")).read_text()
    root = ET.fromstring(urdf)
    systems = root.findall("ros2_control")
    prefix = None
    if arg("mode") == "vcan":
        validate_link(iface)
        if (len(systems) != 1 or
                systems[0].findtext("hardware/plugin") != "mr2_can_hardware_interface/CanHW" or
                any(j.findtext("param[@name='can_iface']") != iface
                    for j in systems[0].findall("joint"))):
            raise ValueError("CanHW must use only the validated virtual interface")
        prefix = ["python3 -m mr2_simulation.training " + iface + " " + year]
    elif not systems or any(s.findtext("hardware/plugin") != "mr2_lite_control/Direct"
                            for s in systems):
        raise ValueError("Expected Lite direct hardware")

    controllers = ["joint_state_broadcaster", "rover_controller"]
    paths = simulation_controllers(year, arm=arm == "legacy")
    actions = [
        robot_state_publisher_node({"robot_description": ParameterValue(urdf, value_type=str)}, True),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            prefix=prefix,
            parameters=[*paths, {"use_sim_time": True}],
            on_exit=Shutdown(reason="Lite controller manager stopped"),
        ),
    ]
    if arm == "legacy":
        from mr2_simulation.training_servo import training_servo

        controllers.extend(["manipulator_controller", "gripper_controller"])
        actions.extend(training_servo(urdf))
    return actions + controller_spawners(controllers)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model"),
        DeclareLaunchArgument("year", choices=["2026", "2027"]),
        DeclareLaunchArgument("mode", choices=["direct", "vcan"]),
        DeclareLaunchArgument("arm", choices=["none", "legacy", "2027"]),
        DeclareLaunchArgument("iface", default_value=""),
        OpaqueFunction(function=start),
    ])
