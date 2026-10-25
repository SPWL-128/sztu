"""M1 launch: Gazebo Classic (paused) + layout/three-robot bringup."""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    models_dir = Path(os.environ.get("EXP6_MODELS", root / "models"))
    worlds_dir = Path(os.environ.get("EXP6_WORLDS", root / "worlds"))
    logs_dir = Path(os.environ.get("EXP6_LOGS", root / "logs"))
    gazebo_share = Path(get_package_share_directory("gazebo_ros"))

    model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    gazebo_model_path = str(models_dir)
    if model_path:
        gazebo_model_path += os.pathsep + model_path

    world = str(worlds_dir / "exp6_building.world")
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / "launch" / "gzserver.launch.py")),
        launch_arguments={"world": world, "pause": "true", "verbose": "true"}.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / "launch" / "gzclient.launch.py")),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    bringup = Node(
        package="exp6_bringup",
        executable="m1_bringup",
        name="exp6_bringup",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "layout": str(config_dir / "world_layout.yaml"),
            "robots": str(config_dir / "robots.yaml"),
            "bringup_config": str(config_dir / "bringup.yaml"),
            "profile": LaunchConfiguration("profile"),
            "run_id": LaunchConfiguration("run_id"),
            "test_id": os.environ.get("EXP6_TEST_ID", ""),
            "case": os.environ.get("EXP6_CASE", "m1_world"),
            "seed": LaunchConfiguration("seed"),
            "robot_filter": LaunchConfiguration("robot_filter"),
            "models_dir": str(models_dir),
            "logs_dir": str(logs_dir),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("profile", default_value="m1"),
        DeclareLaunchArgument("run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("robot_filter", default_value=""),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        gzserver,
        gzclient,
        bringup,
    ])
