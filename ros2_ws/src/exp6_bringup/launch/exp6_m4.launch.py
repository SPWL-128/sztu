"""M4/M5 demo launch.

``nav:=true``  reuses the verified M2 stack (FAST-LIO + open3d + nav3d +
navigate_server) with the m4 bringup profile, then adds perception, grasp,
stance planning and the mission node.
``nav:=false`` starts only Gazebo + robot + perception + grasp for the
stationary grasp test.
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


def _load(path: Path) -> dict:
    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _perception_node(config_dir: Path, robot: str, run_id: str):
    return Node(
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
            "case": os.environ.get("EXP6_CASE", "m4_grasp"),
            "test_id": os.environ.get("EXP6_TEST_ID", ""),
            "detector_backend": LaunchConfiguration("backend"),
            "logs_dir": os.environ.get("EXP6_LOGS",
                                       str(Path(os.environ.get("EXP6_ROOT",
                                                              Path.cwd())) / "logs")),
        }],
    )


def _setup(context, *_args, **_kwargs):
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    share = Path(get_package_share_directory("exp6_bringup"))
    robot = LaunchConfiguration("robot").perform(context) or "robot1"
    run_id = LaunchConfiguration("run_id").perform(context)
    nav = LaunchConfiguration("nav").perform(context).lower() in (
        "true", "1", "yes")
    with_mission = LaunchConfiguration("with_mission").perform(context).lower() in (
        "true", "1", "yes")

    if nav:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / "launch" / "exp6_m2_2.launch.py")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "robot": robot,
                "run_id": run_id,
                "profile": "m4",
                "with_perception": "true",
                "perception_backend": LaunchConfiguration("backend"),
                "spawn_overrides": LaunchConfiguration("spawn_overrides"),
            }.items(),
        )
    else:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / "launch" / "exp6_m1.launch.py")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "robot_filter": robot,
                "profile": "m4",
                "run_id": run_id,
                "spawn_overrides": LaunchConfiguration("spawn_overrides"),
                "world": LaunchConfiguration("world"),
            }.items(),
        )

    actions = [stack]
    if not nav:
        actions.append(_perception_node(config_dir, robot, run_id))

    grasp = Node(
        package="exp6_grasp",
        executable="grasp_server",
        name="grasp_server",
        namespace=f"/{robot}",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "config_file": str(config_dir / "mission.yaml"),
            "robot_id": robot,
            "logs_dir": os.environ.get("EXP6_LOGS", str(root / "logs")),
            "run_id": run_id,
            "case": os.environ.get("EXP6_CASE", "m4_grasp"),
            "test_id": os.environ.get("EXP6_TEST_ID", ""),
            "seed": LaunchConfiguration("seed"),
        }],
    )
    actions.append(grasp)

    if nav:
        planner = Node(
            package="exp6_grasp",
            executable="stance_planner",
            name="stance_planner",
            namespace=f"/{robot}",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "config_file": str(config_dir / "mission.yaml"),
                "map_path": LaunchConfiguration("map_pcd"),
                "floor_z": 0.0605,
            }],
        )
        actions.append(planner)

    if with_mission:
        mission = Node(
            package="exp6_mission",
            executable="mission_server",
            name="mission_server",
            namespace=f"/{robot}",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "config_file": str(config_dir / "mission.yaml"),
                "nav_targets": str(config_dir / "nav_targets.yaml"),
                "robot_id": robot,
                "logs_dir": os.environ.get("EXP6_LOGS", str(root / "logs")),
                "run_id": run_id,
                "case": os.environ.get("EXP6_CASE", "m5_pick_place"),
                "test_id": os.environ.get("EXP6_TEST_ID", ""),
                "seed": LaunchConfiguration("seed"),
            }],
        )
        actions.append(mission)
    return actions


def generate_launch_description() -> LaunchDescription:
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    worlds_dir = Path(os.environ.get("EXP6_WORLDS", root / "worlds"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("nav", default_value="true"),
        DeclareLaunchArgument("with_mission", default_value="false"),
        DeclareLaunchArgument(
            "backend", default_value="",
            description="perception backend override: yolo_obb | color_obb"),
        DeclareLaunchArgument(
            "map_pcd", default_value=str(root / "maps" / "exp6_nav_F1.pcd")),
        DeclareLaunchArgument(
            "spawn_overrides", default_value="",
            description="robot:x,y,z,yaw spawn override"),
        DeclareLaunchArgument(
            "world", default_value=str(worlds_dir / "exp6_building.world")),
        OpaqueFunction(function=_setup),
    ])
