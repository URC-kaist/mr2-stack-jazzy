"""Select new motor plugins and geometry through the existing real launch."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from mr2_rover_description.launch_common import controller_spawners


def generate_launch_description():
    share = FindPackageShare("mr2_rover_description")
    temperature_spawners = controller_spawners(["motor_temperature_broadcaster"], start_after=6.0)
    return LaunchDescription([
        DeclareLaunchArgument("can_iface", default_value="can0", description="New rover CAN, already configured at 1 Mbps"),
        DeclareLaunchArgument("motor_config", default_value=PathJoinSubstitution([share, "config", "hardware", "new_rover_motors.yaml"])),
        DeclareLaunchArgument("enable_manipulator_module", default_value="false"),
        DeclareLaunchArgument("enable_autonomous_module", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "real.launch.py"])),
            launch_arguments={
                "rover_variant": "new_motors",
                "can_iface": LaunchConfiguration("can_iface"),
                "motor_config": LaunchConfiguration("motor_config"),
                "controller_config": PathJoinSubstitution([share, "config", "controllers", "new_rover_controllers.yaml"]),
                "enable_manipulator_module": LaunchConfiguration("enable_manipulator_module"),
                "enable_autonomous_module": LaunchConfiguration("enable_autonomous_module"),
            }.items()),
        *temperature_spawners,
    ])
