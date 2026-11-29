"""Demo bringup launch: Gazebo Classic (paused) + layout/robot bringup + A1 controller."""

from __future__ import annotations

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *_args, **_kwargs):
    start = LaunchConfiguration("start_locomotion").perform(context).lower()
    if start not in ("true", "1", "yes"):
        return []
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    logs_dir = Path(os.environ.get("EXP6_LOGS", root / "logs"))
    profile = LaunchConfiguration("profile").perform(context) or "demo"
    run_id = LaunchConfiguration("run_id").perform(context)
    robots = yaml.safe_load(
        (config_dir / "robots.yaml").read_text(encoding="utf-8"))["robots"]
    bringup = yaml.safe_load(
        (config_dir / "bringup.yaml").read_text(encoding="utf-8"))[profile]
    gait = LaunchConfiguration("gait").perform(context).strip().lower()
    if gait in ("trot", "rl"):
        bringup["gait_backend"] = gait
    policy = LaunchConfiguration("rl_policy").perform(context).strip().lower()
    if policy in ("plane", "stair"):
        bringup["rl_policy"] = policy
    selected = {
        item.strip()
        for item in LaunchConfiguration("robot_filter").perform(context).split(",")
        if item.strip()
    }
    nodes = []
    for robot in robots:
        if selected and robot["id"] not in selected:
            continue
        nodes.append(Node(
            package="exp6_locomotion",
            executable="unitree_supervisor",
            name="unitree_supervisor",
            namespace=robot["namespace"],
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "robot_id": robot["id"],
                "namespace": robot["namespace"],
                "robot_name": robot["id"],
                "controller_manager": robot["controller_manager"],
                "controllers": bringup["controllers"],
                "ready_topic": "locomotion/ready",
                "status_topic": "wbc/status",
                "locomotion_status_topic": "locomotion/status",
                "logs_dir": str(logs_dir),
                "run_id": run_id,
                "start_delay_s": 0.0,
                "controller_timeout_s": 180.0,
                "robot_mass_kg": float(bringup.get("robot_mass_kg", 0.0)),
                "gait_backend": str(bringup.get("gait_backend", "trot")),
                "rl_policy": str(bringup.get("rl_policy", "plane")),
            }],
        ))
    return nodes


def generate_launch_description() -> LaunchDescription:
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    config_dir = Path(os.environ.get("EXP6_CONFIG", root / "config"))
    models_dir = Path(os.environ.get("EXP6_MODELS", root / "assets" / "models"))
    worlds_dir = Path(os.environ.get("EXP6_WORLDS", root / "assets" / "worlds"))
    logs_dir = Path(os.environ.get("EXP6_LOGS", root / "logs"))
    gazebo_share = Path(get_package_share_directory("gazebo_ros"))

    model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    gazebo_model_path = str(models_dir)
    if model_path:
        gazebo_model_path += os.pathsep + model_path

    world = LaunchConfiguration("world")
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / "launch" / "gzserver.launch.py")),
        launch_arguments={"world": world, "pause": "true", "verbose": "true",
                          "params_file": str(config_dir / "gazebo.yaml")}.items(),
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
            "case": os.environ.get("EXP6_CASE", "demo"),
            "seed": LaunchConfiguration("seed"),
            "robot_filter": LaunchConfiguration("robot_filter"),
            "spawn_overrides": LaunchConfiguration("spawn_overrides"),
            "models_dir": str(models_dir),
            "logs_dir": str(logs_dir),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("profile", default_value="demo"),
        DeclareLaunchArgument(
            "gait", default_value="config",
            description="gait override: config | trot | rl"),
        DeclareLaunchArgument(
            "rl_policy", default_value="config",
            description="RL policy override: config | plane | stair"),
        DeclareLaunchArgument("run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("robot_filter", default_value=""),
        DeclareLaunchArgument("spawn_overrides", default_value=""),
        DeclareLaunchArgument("start_locomotion", default_value="true"),
        DeclareLaunchArgument("world", default_value=str(worlds_dir / "exp6_building.world")),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        gzserver,
        gzclient,
        bringup,
        OpaqueFunction(function=_launch_setup),
    ])
