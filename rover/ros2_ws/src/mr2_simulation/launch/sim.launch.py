import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from mr2_simulation.gazebo_model import write_gazebo_model
from mr2_rover_description.models import controller_files
from mr2_launch.launch_common import (
    controller_spawners,
    declare_can_iface,
    declare_controller_config,
    robot_state_publisher_node,
)


def _spawn_rover(context, xacro_file, mappings, use_sim_time):
    """Use one URDF for ROS and derive a DART-compatible SDF for Gazebo."""
    resolved = {name: value.perform(context) for name, value in mappings.items()}
    controller_files("2026", override=resolved["ros2_control_config"])
    urdf_xml = xacro.process_file(
        xacro_file.perform(context), mappings=resolved,
    ).toxml()
    temporary_model = tempfile.TemporaryDirectory(prefix="mr2-gazebo-")
    try:
        sdf_path = write_gazebo_model(urdf_xml, temporary_model.name)
        rsp = robot_state_publisher_node(
            {"robot_description": ParameterValue(urdf_xml, value_type=str)},
            use_sim_time,
        )
        spawn = TimerAction(
            period=2.0,
            actions=[Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-file", str(sdf_path), "-name", "rover", "-z", "0.478"],
            )],
        )
    except Exception:
        temporary_model.cleanup()
        raise

    def cleanup(_context):
        temporary_model.cleanup()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=cleanup),
        ])),
        LogInfo(msg="Gazebo model (ROS rocker mimic retained): " + str(sdf_path)),
        rsp,
        spawn,
    ]


def generate_launch_description():
    desc_pkg = FindPackageShare("mr2_rover_description")
    sim_share_dir = get_package_share_directory("mr2_simulation")

    xacro_file = PathJoinSubstitution([sim_share_dir, "2026", "rover.urdf.xacro"])
    world_file = PathJoinSubstitution([sim_share_dir, "worlds", "world.sdf"])

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time; normally true for Gazebo workflows",
    )
    enable_manipulator_module = LaunchConfiguration("enable_manipulator_module")
    enable_manipulator_module_arg = DeclareLaunchArgument(
        "enable_manipulator_module",
        default_value="false",
        description="Enable manipulator URDF and ros2_control in simulation",
    )
    enable_autonomous_module = LaunchConfiguration("enable_autonomous_module")
    enable_autonomous_module_arg = DeclareLaunchArgument(
        "enable_autonomous_module",
        default_value="true",
        description="Enable autonomous camera module (front_camera) in URDF and Gazebo sensors",
    )

    can_iface, can_iface_arg = declare_can_iface(
        description="CAN interface used by the AK servo hardware",
    )

    controller_config, controller_config_arg = declare_controller_config(
        default_value=PathJoinSubstitution(
            [desc_pkg, "2026", "controllers", "drive.yaml"]
        ),
        description="YAML file with controller manager configuration",
    )

    xacro_mappings = {
        "ros2_control_mode": TextSubstitution(text="gazebo"),
        "can_iface": can_iface,
        "ros2_control_config": controller_config,
        "enable_manipulator_module": enable_manipulator_module,
        "enable_autonomous_module": enable_autonomous_module,
    }

    headless = LaunchConfiguration("headless")
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo without GUI",
    )

    # ───── Gazebo (use ros_gz_sim launcher) ──────────────────────────────
    gz_args = [
        PythonExpression(
            [
                "'-r --headless-rendering -s ' if '",
                headless,
                "' == 'true' else '-r '",
            ]
        ),
        world_file,
    ]
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={"gz_args": gz_args, "gz_version": "8"}.items(),
    )

    # ros2_control receives the original robot_description, including mimic.
    rover_model = OpaqueFunction(
        function=_spawn_rover,
        kwargs={
            "xacro_file": xacro_file,
            "mappings": xacro_mappings,
            "use_sim_time": use_sim_time,
        },
    )

    battery_emulator_1 = Node(
        package="mr2_battery_monitor",
        executable="battery_emulator_node",
        name="battery_1",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("battery/telemetry", "battery_1/telemetry"),
            ("battery/state", "battery_1/state"),
        ],
    )

    battery_emulator_2 = Node(
        package="mr2_battery_monitor",
        executable="battery_emulator_node",
        name="battery_2",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"state_of_charge_pct": 65.0, "pack_voltage_v": 38.0},
        ],
        remappings=[
            ("battery/telemetry", "battery_2/telemetry"),
            ("battery/state", "battery_2/state"),
        ],
    )

    bridge_config_path = os.path.join(
        sim_share_dir,
        "config",
        "gz_bridge_topics.yaml",
    )
    with open(bridge_config_path, "r", encoding="utf-8") as bridge_config:
        bridge_topics = yaml.safe_load(bridge_config).get("topics", [])
    bridge_args = [
        f"{topic['name']}@{topic['ros_type']}@{topic['gz_type']}"
        for topic in bridge_topics
    ]

    # Let Gazebo Harmonic resolve package assets (meshes/textures/etc.).
    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    gz_resource_path = (
        f"{existing_gz_path}:{sim_share_dir}" if existing_gz_path else sim_share_dir
    )
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=bridge_args,
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("/world/empty_world/clock", "/clock"),
            ("/imu", "/rgbd_camera/imu"),  # match RealSense IMU topic used in robot_localization
            ("/rgbd_camera/image", "/rgbd_camera/color/image_raw"),
            ("/rgbd_camera/camera_info", "/rgbd_camera/color/camera_info"),
            ("/rgbd_camera/depth_image", "/rgbd_camera/aligned_depth_to_color/image_raw"),
            ("/rgbd_camera/points", "/rgbd_camera/depth/color/points"),
            ("/front_camera/image", "/front_camera/image_raw"),
        ],
        output="screen",
    )

    # ───── load controllers (after ros2_control is running) ─────────────
    spawners = controller_spawners(
        ["joint_state_broadcaster", "rover_controller"],
        start_after=2.0,
        interval=2.0,
    )
    manipulator_spawner = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["manipulator_controller"],
                output="screen",
                condition=IfCondition(enable_manipulator_module),
            )
        ],
    )

    return LaunchDescription(
        [
            headless_arg,
            use_sim_time_arg,
            enable_manipulator_module_arg,
            enable_autonomous_module_arg,
            can_iface_arg,
            controller_config_arg,
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
            gz_sim,
            rover_model,
            battery_emulator_1,
            battery_emulator_2,
            *spawners,
            manipulator_spawner,
            gz_bridge,
        ]
    )
