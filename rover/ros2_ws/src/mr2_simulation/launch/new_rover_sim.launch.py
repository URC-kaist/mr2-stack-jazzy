"""Launch the STEP-based drive chassis with native bilateral rocker coupling."""

import asyncio
import shlex
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueCoroutine,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnExecutionComplete
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mr2_launch.launch_common import (
    controller_spawners,
    robot_state_publisher_node,
)
from mr2_simulation.training import description, simulation_controllers


def start_gazebo(context):
    gz = Path(get_package_share_directory("ros_gz_sim"))
    # The legacy rover's DART conversion removes mimic. Keep it in this model.
    args = ["-r", "--physics-engine", "gz-physics-bullet-featherstone-plugin"]
    gui = LaunchConfiguration("gui_config").perform(context)
    if LaunchConfiguration("headless").perform(context) == "true":
        args.append("-s")
        if LaunchConfiguration("camera_config").perform(context):
            args.append("--headless-rendering")
    elif gui:
        args.extend(["--gui-config", gui])
    args.append(LaunchConfiguration("world").perform(context))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz / "launch" / "gz_sim.launch.py")),
            launch_arguments={
                "gz_args": shlex.join(args),
                "gz_version": "8",
                "on_exit_shutdown": "true",
            }.items(),
        )
    ]


def activation_ready(context, task):
    # Launch also emits ExecutionComplete for cancelled and failed actions.
    return not context.is_shutdown and not task.cancelled() and task.exception() is None


async def wait_for_cameras(context, topics, timeout=40):
    # The first render can stall physics after the virtual CAN socket opens.
    # Wait for actual frames before starting time-sensitive actuator handshakes.
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node as Transport

    transport = Transport()
    pending = set(topics)
    try:
        for topic in topics:
            transport.subscribe(Image, topic, lambda msg, t=topic: pending.discard(t))
        async with asyncio.timeout(timeout):
            while pending:
                await asyncio.sleep(0.05)
    except TimeoutError:
        raise RuntimeError(f"No first Gazebo frame on {sorted(pending)}") from None
    finally:
        for topic in topics:
            transport.unsubscribe(topic)


def spawn(context):
    mode = LaunchConfiguration("mode").perform(context)
    iface = LaunchConfiguration("can_iface").perform(context)
    arm = LaunchConfiguration("arm").perform(context)
    year = LaunchConfiguration("year").perform(context)
    urdf = description(
        mode, iface, LaunchConfiguration("camera_config").perform(context), arm, year
    )
    controllers = ["joint_state_broadcaster", "rover_controller"]
    if arm == "legacy":
        controllers += ["manipulator_controller", "gripper_controller"]
    actions = []
    activation = controller_spawners(controllers)
    if arm == "2027":
        actions.append(Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="arm_2027_bridge",
            arguments=[
                "/arm_2027/states@sensor_msgs/msg/JointState[gz.msgs.Model",
                *[f"/arm_2027/J{i}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double" for i in range(1, 7)],
            ],
            remappings=[("/arm_2027/states", "/joint_states")],
        ))
    if arm == "legacy":
        from mr2_simulation.training_servo import training_servo

        actions.extend(training_servo(urdf))
    if mode == "vcan":
        if arm != "none":
            passive = "/new_rover/passive_joints"
            actions.append(
                Node(
                    package="ros_gz_bridge",
                    executable="parameter_bridge",
                    name="training_passive_bridge",
                    arguments=[passive + "@sensor_msgs/msg/JointState[gz.msgs.Model"],
                    remappings=[(passive, "/joint_states")],
                )
            )
        paths = simulation_controllers(year, arm=arm == "legacy")
        actions.append(AppendEnvironmentVariable(
            "GZ_SIM_SYSTEM_PLUGIN_PATH",
            str(Path(get_package_prefix("mr2_rover_gazebo")) / "lib"),
        ))
        activation.insert(0, Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            prefix=["python3 -m mr2_simulation.training " + iface + " " + year],
            parameters=[*paths, {"use_sim_time": True}],
        ))

    if LaunchConfiguration("camera_config").perform(context):
        cameras = ET.fromstring(urdf).findall("./gazebo/sensor[@type='camera']/topic")
        ready = OpaqueCoroutine(coroutine=wait_for_cameras, args=[[t.text for t in cameras]])

        def after_frames(event, context):
            if activation_ready(context, event.action.get_asyncio_future()):
                return activation

        handler = OnExecutionComplete(target_action=ready, on_completion=after_frames)
        actions.extend([RegisterEventHandler(handler), ready])
    else:
        actions.extend(activation)

    return actions + [
        OpaqueFunction(function=start_gazebo),
        robot_state_publisher_node(
            {"robot_description": ParameterValue(urdf, value_type=str)}, True
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=[
                "-topic",
                "/robot_description",
                "-name",
                "rover",
                "-z",
                "0.463" if year == "2027" else "0.478",
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("mr2_rover_description"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("year", default_value="2027", choices=["2026", "2027"]),
            DeclareLaunchArgument("arm", default_value="none", choices=["none", "legacy", "2027"]),
            DeclareLaunchArgument("mode", default_value="direct", choices=["direct", "vcan"]),
            DeclareLaunchArgument("can_iface", default_value="vcan83"),
            DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("camera_config", default_value=""),
            DeclareLaunchArgument("gui_config", default_value=""),
            DeclareLaunchArgument("world", default_value=str(Path(get_package_share_directory("mr2_simulation")) / "worlds" / "new_rover.sdf")),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(share.parent)),
            OpaqueFunction(function=spawn),
        ]
    )
