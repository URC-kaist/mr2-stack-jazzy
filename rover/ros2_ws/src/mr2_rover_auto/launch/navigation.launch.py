import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    pkg_share = get_package_share_directory("mr2_rover_auto")
    nav2_launch = os.path.join(pkg_share, "launch", "nav2.launch.py")
    pipeline_launch = os.path.join(pkg_share, "launch", "traversability_pipeline.launch.py")
    action_launch = os.path.join(pkg_share, "launch", "action.launch.py")
    path_to_geopath_launch = os.path.join(pkg_share, "launch", "path_to_geopath.launch.py")

    launch_args = [
        DeclareLaunchArgument(
            "mode",
            default_value="sim",
            description="Operating mode: 'sim' or 'real'",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=PythonExpression(
                ["'true' if '", LaunchConfiguration("mode"), "' == 'sim' else 'false'"]
            ),
            description="Use simulation time; defaults to true in sim mode and false in real",
        ),
        DeclareLaunchArgument(
            "launch_actions",
            default_value="true",
            description="Launch mission/action servers",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(pkg_share, "maps", "map0p4.yaml"),
            description="Occupancy grid YAML passed to Nav2 map_server",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(pkg_share, "config", "nav2_params.yaml"),
            description="Nav2 parameters file",
        ),
        # Nav2 1.3.14 and older crash on shutdown when composed (ros-navigation/navigation2#6937, #16).
        # False avoids it but adds about 10 processes, and with localhost-only discovery ROS 2 Jazzy
        # silently drops processes beyond 32 per machine (ros2/rmw_fastrtps#984).
        DeclareLaunchArgument(
            "use_composition",
            default_value="True",
            description="Run all Nav2 nodes in one process",
        ),
    ]

    pipeline_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pipeline_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # Dedicated arg name in traversability_pipeline.launch.py to avoid
            # clashing with Nav2's params_file.
            "trav_params_file": os.path.join(pkg_share, "config", "trav_pipeline.yaml"),
        }.items(),
    )

    nav2_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_composition": LaunchConfiguration("use_composition"),
        }.items(),
    )

    action_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(action_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("launch_actions")),
    )

    path_to_geopath_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path_to_geopath_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )

    return LaunchDescription(
        launch_args + [pipeline_include, nav2_include, action_include, path_to_geopath_include]
    )
