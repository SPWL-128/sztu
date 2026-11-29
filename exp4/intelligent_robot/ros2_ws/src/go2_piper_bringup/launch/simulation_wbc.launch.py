from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    default_world = os.path.join(
        share, "worlds", "floor1_navigation_course_obstacles.world")
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "simulation.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "mode": LaunchConfiguration("mode"),
            "world": LaunchConfiguration("world"),
            "enable_policy": LaunchConfiguration("enable_policy"),
            "trace_path": LaunchConfiguration("trace_path"),
            "trace_max_samples": LaunchConfiguration("trace_max_samples"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
            "publish_odom_tf": "false",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("mode", default_value="physics"),
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("enable_policy", default_value="true"),
        DeclareLaunchArgument("trace_path", default_value=""),
        DeclareLaunchArgument("trace_max_samples", default_value="1000"),
        DeclareLaunchArgument("spawn_x", default_value="-4.0"),
        DeclareLaunchArgument("spawn_y", default_value="-2.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("freeze_arm_mode", default_value="startup"),
        simulation,
    ])
