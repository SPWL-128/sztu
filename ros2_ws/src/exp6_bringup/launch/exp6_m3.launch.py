"""M3 launch: flat world + F1 layout + robot1 at the perception stance + D435i 6D perception.

The robot is spawned at ``scene.stance`` from ``config/perception.yaml`` (a
``spawn_overrides`` string handed to ``exp6_m1.launch.py``), the ViperX-300
unfolds to the perception arm pose from ``bringup.yaml`` profile ``m3``, and
``exp6_perception`` publishes cube 6D poses in ``<robot>/base``.
"""

from __future__ import annotations

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _perception_config(config_dir: Path) -> dict:
    path = config_dir / "perception.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _launch_setup(context, *_args, **_kwargs):
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    share = Path(get_package_share_directory("exp6_bringup"))
    perception = _perception_config(config_dir)
    scene = perception.get("scene") or {}

    robot = LaunchConfiguration("robot").perform(context) or scene.get("robot", "robot1")
    spawn_text = LaunchConfiguration("spawn").perform(context)
    if not spawn_text:
        values = scene.get("spawn") or scene.get("stance", [])
        spawn_text = ",".join(str(value) for value in values)
    spawn_values = [float(item) for item in spawn_text.replace(",", " ").split()]
    if len(spawn_values) != 4:
        raise RuntimeError(f"spawn needs 4 values [x,y,z,yaw]: {spawn_text}")
    spawn = ",".join(f"{value:.4f}" for value in spawn_values)
    run_id = LaunchConfiguration("run_id").perform(context)

    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch" / "exp6_m1.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "profile": "m3",
            "robot_filter": robot,
            "world": LaunchConfiguration("world"),
            "run_id": run_id,
            "spawn_overrides": f"{robot}:{spawn}",
        }.items(),
    )
    perception_node = Node(
        package="exp6_perception",
        executable="perception_node",
        name="perception",
        namespace=f"/{robot}",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "config_file": str(config_dir / "perception.yaml"),
            "robot_id": robot,
            "namespace": f"/{robot}",
            "run_id": run_id,
            "case": os.environ.get("EXP6_CASE", "m3_perception"),
            "test_id": os.environ.get("EXP6_TEST_ID", ""),
            "detector_backend": LaunchConfiguration("backend"),
            "logs_dir": os.environ.get("EXP6_LOGS", str(root / "logs")),
        }],
    )
    return [include, perception_node]


def generate_launch_description() -> LaunchDescription:
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    worlds_dir = Path(os.environ.get("EXP6_WORLDS", root / "worlds"))
    perception = _perception_config(config_dir)
    scene = perception.get("scene") or {}
    world = scene.get("world", "worlds/exp6_flat.world")
    world_path = Path(world)
    if not world_path.is_absolute():
        world_path = root / world_path

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui", default_value="false", description="start gzclient"),
        DeclareLaunchArgument(
            "robot", default_value=scene.get("robot", "robot1")),
        DeclareLaunchArgument(
            "spawn", default_value="",
            description="x,y,z,yaw spawn override; empty = config/perception.yaml scene.spawn"),
        DeclareLaunchArgument(
            "world", default_value=str(world_path)),
        DeclareLaunchArgument(
            "backend", default_value="",
            description="detector backend override: yolo_obb | color_obb; empty = config"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        OpaqueFunction(function=_launch_setup),
    ])
