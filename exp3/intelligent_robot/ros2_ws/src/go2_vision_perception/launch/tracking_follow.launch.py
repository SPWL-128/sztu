"""阶段2（集成）：只起 tracker + follow_controller（不经 dog_command_mux）。

集成栈里 /cmd_vel_follow 直接并入 twist_mux（`tracking` 通道），
所以这里不需要 dog_command_mux；空闲时 follow 节点静默，导航通道可正常接管。

用法:
  ros2 launch go2_vision_perception tracking_follow.launch.py \
      params_file:=<...>/config/tracking_params_avoid.yaml
"""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("go2_vision_perception")
    default_params = os.path.join(package_share, "config", "tracking_params_avoid.yaml")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Tracker + follow-controller parameter file",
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
    ])
