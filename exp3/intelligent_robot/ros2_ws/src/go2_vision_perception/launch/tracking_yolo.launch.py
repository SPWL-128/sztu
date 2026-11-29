"""阶段3：YOLO 检测后端（与 tracking_follow.launch.py 同构，只把检测节点换成 yolo_tracker_node.py）。

接口完全一致（/target_tracker/bbox + /target_tracker/distance），follow/mux/twist_mux 无需改动。

用法:
  ros2 launch go2_vision_perception tracking_yolo.launch.py \
      weights:=/home/spwl/week3/exp3/weights/exp3_yolo.pt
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
    default_params = os.path.join(package_share, "config", "tracking_params.yaml")
    params_file = LaunchConfiguration("params_file")
    weights = LaunchConfiguration("weights")
    imgsz = LaunchConfiguration("imgsz")
    conf = LaunchConfiguration("conf")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="Follow-controller parameter file"),
        DeclareLaunchArgument("weights", default_value="weights/exp3_yolo.pt",
                              description="自训练 YOLO 权重路径（建议绝对路径）"),
        DeclareLaunchArgument("imgsz", default_value="480"),
        DeclareLaunchArgument("conf", default_value="0.35"),
        Node(
            package="go2_vision_perception",
            executable="yolo_tracker_node.py",
            name="yolo_tracker",
            output="screen",
            parameters=[{
                "weights": weights,
                "imgsz": imgsz,
                "conf": conf,
            }],
        ),
        Node(
            package="go2_vision_perception",
            executable="follow_controller.py",
            name="follow_controller",
            output="screen",
            parameters=[params_file],
        ),
    ])
