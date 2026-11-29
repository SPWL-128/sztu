from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("go2_vision_perception")
    default_params = os.path.join(package_share, "config", "tracking_params.yaml")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Target tracker and follow-controller parameter file",
        ),
        Node(
            package="go2_vision_perception",
            executable="tracker_node.py",
            name="tracker_node",
            output="screen",
            parameters=[params_file],
        ),
        Node(
            package="go2_vision_perception",
            executable="follow_controller.py",
            name="follow_controller",
            output="screen",
            parameters=[params_file],
        ),
        Node(
            package="go2_vision_perception",
            executable="dog_command_mux.py",
            name="dog_command_mux",
            output="screen",
            parameters=[params_file],
        ),
    ])
