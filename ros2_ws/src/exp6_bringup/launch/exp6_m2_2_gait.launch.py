"""Standalone M2.2 gait run: M1 bringup + A1 native non-RL controller."""

from __future__ import annotations

import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *_args, **_kwargs):
    run_id = LaunchConfiguration("run_id").perform(context)
    if not run_id:
        run_id = datetime.now().strftime("%Y%m%d-%H%M%S") + "-m22gait"
    m1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory("exp6_bringup"))
            / "launch" / "exp6_m1.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "profile": "m2_2_gait",
            "robot_filter": LaunchConfiguration("robot"),
            "run_id": run_id,
            "seed": LaunchConfiguration("seed"),
        }.items(),
    )
    return [m1]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        OpaqueFunction(function=_launch_setup),
    ])
