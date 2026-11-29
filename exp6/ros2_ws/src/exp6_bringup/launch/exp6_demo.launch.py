"""exp6 demo launch.

``nav:=true`` starts Gazebo + bringup + FAST-LIO/open3d/nav3d + perception,
then the grasp, stance and mission nodes.  ``nav:=false`` starts only Gazebo +
robot + perception + grasp for a stationary grasp test.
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
            "case": os.environ.get("EXP6_CASE", "demo"),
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
    profile = LaunchConfiguration("profile").perform(context) or "demo"
    localization_map = LaunchConfiguration(
        "localization_map_pcd").perform(context)
    if not localization_map and profile == "cross_floor":
        localization_map = str(
            root / "assets" / "maps" / "exp6_nav_shell_all.pcd")
    nav = LaunchConfiguration("nav").perform(context).lower() in (
        "true", "1", "yes")
    with_mission = LaunchConfiguration("with_mission").perform(context).lower() in (
        "true", "1", "yes")
    mission_cfg = _load(config_dir / "mission.yaml")
    grasp_point = mission_cfg.get("grasp_point") or {}

    if nav:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / "launch" / "exp6_nav_stack.launch.py")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "robot": robot,
                "run_id": run_id,
                "profile": profile,
                "localization_map_pcd": localization_map,
                "gait": LaunchConfiguration("gait"),
                "rl_policy": LaunchConfiguration("rl_policy"),
                "ready_token": "DEMO_READY",
                "with_perception": "true",
                "perception_backend": LaunchConfiguration("backend"),
                "spawn_overrides": LaunchConfiguration("spawn_overrides"),
                "world": LaunchConfiguration("world"),
            }.items(),
        )
    else:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / "launch" / "exp6_m1.launch.py")),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "robot_filter": robot,
                "profile": profile,
                "run_id": run_id,
                "gait": LaunchConfiguration("gait"),
                "rl_policy": LaunchConfiguration("rl_policy"),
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
            "case": os.environ.get("EXP6_CASE", "demo"),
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
                "world_layout": str(config_dir / "world_layout.yaml"),
                "maps_dir": str(root / "assets" / "maps"),
                "floor_z": 0.0605,
                "footprint_radius": float(
                    grasp_point.get("footprint_radius", 0.26)),
                "stance_clearance": float(
                    grasp_point.get("stance_clearance", 0.05)),
                "exclude_block_radius": float(
                    grasp_point.get("exclude_block_radius", 0.10)),
                "map_max_height": float(
                    grasp_point.get("map_max_height", 0.55)),
            }],
        )
        actions.append(planner)

    if with_mission:
        skill_server = Node(
            package="exp6_skill_server",
            executable="skill_server",
            name="skill_server",
            namespace=f"/{robot}",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "config_file": str(config_dir / "mission.yaml"),
                "nav_targets": str(config_dir / "nav_targets.yaml"),
                "world_layout": str(config_dir / "world_layout.yaml"),
                "robot_id": robot,
                "logs_dir": os.environ.get("EXP6_LOGS", str(root / "logs")),
                "run_id": run_id,
                "case": os.environ.get("EXP6_CASE", "demo"),
                "test_id": os.environ.get("EXP6_TEST_ID", ""),
                "seed": LaunchConfiguration("seed"),
            }],
        )
        actions.append(skill_server)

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
                "world_layout": str(config_dir / "world_layout.yaml"),
                "bt_tree": "",
                "robot_id": robot,
                "logs_dir": os.environ.get("EXP6_LOGS", str(root / "logs")),
                "run_id": run_id,
                "case": os.environ.get("EXP6_CASE", "demo"),
                "test_id": os.environ.get("EXP6_TEST_ID", ""),
                "seed": LaunchConfiguration("seed"),
            }],
        )
        actions.append(mission)
    return actions


def generate_launch_description() -> LaunchDescription:
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    worlds_dir = Path(os.environ.get("EXP6_WORLDS", root / "assets" / "worlds"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument("profile", default_value="demo"),
        DeclareLaunchArgument(
            "localization_map_pcd", default_value="",
            description="open3d map; cross_floor defaults to the merged shell map"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("nav", default_value="true"),
        DeclareLaunchArgument("with_mission", default_value="false"),
        DeclareLaunchArgument(
            "gait", default_value="config",
            description="gait override: config | trot | rl"),
        DeclareLaunchArgument(
            "rl_policy", default_value="config",
            description="RL policy override: config | plane | stair"),
        DeclareLaunchArgument(
            "backend", default_value="",
            description="perception backend override: yolo_obb | color_obb"),
        DeclareLaunchArgument(
            "map_pcd", default_value=str(root / "assets" / "maps" / "exp6_nav_F1.pcd")),
        DeclareLaunchArgument(
            "spawn_overrides", default_value="",
            description="robot:x,y,z,yaw spawn override"),
        DeclareLaunchArgument(
            "world", default_value=str(worlds_dir / "exp6_building.world")),
        OpaqueFunction(function=_setup),
    ])
