from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("go2_vision_perception")
    go2_config_share = get_package_share_directory("go2_config")
    model_path = os.path.join(package_share, "models")
    go2_launch = os.path.join(go2_config_share, "launch", "gazebo_mid360.launch.py")
    world_path = LaunchConfiguration("world")

    inherited_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    combined_model_path = model_path if not inherited_model_path else model_path + ":" + inherited_model_path

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(package_share, "worlds", "exp1_vision.world"),
            description="World file (exp1_vision.world | exp3_integrated.world)",
        ),
        DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI"),
        DeclareLaunchArgument("rviz", default_value="false", description="Launch RViz"),
        DeclareLaunchArgument("paused", default_value="false", description="Start Gazebo paused"),
        DeclareLaunchArgument(
            "use_slam", default_value="false",
            description="Enable FAST-LIO TF bridge (disable EKF, publish body->base_link)",
        ),
        SetEnvironmentVariable(name="GAZEBO_MODEL_PATH", value=combined_model_path),
        SetEnvironmentVariable(name="GAZEBO_MODEL_DATABASE_URI", value=""),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(go2_launch),
            launch_arguments={
                "world": world_path,
                "gui": LaunchConfiguration("gui"),
                "rviz": LaunchConfiguration("rviz"),
                "paused": LaunchConfiguration("paused"),
                "use_slam": LaunchConfiguration("use_slam"),
                "world_init_x": "0.0",
                "world_init_y": "0.0",
                "world_init_z": "0.275",
                "world_init_heading": "0.0",
            }.items(),
        ),
    ])
