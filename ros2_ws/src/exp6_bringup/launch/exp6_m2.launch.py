"""M2 single-robot 3D navigation launch.

One Gazebo instance + one robot (selected by ``robot``).  All coordinates and
tunables come from config/*.yaml; this file only maps namespaces and topics.
The robot-specific parameter dicts are built inside an OpaqueFunction so the
``robot`` launch argument can select robot1/2/3 at launch time.
"""

from __future__ import annotations

import copy
import math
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
        return yaml.safe_load(stream)


def _robot_context(root: Path, robot_id: str):
    robots = _load(root / "config" / "robots.yaml")["robots"]
    layout = _load(root / "config" / "world_layout.yaml")
    match = [robot for robot in robots if robot["id"] == robot_id]
    if not match:
        raise RuntimeError(f"unknown robot: {robot_id}")
    robot = match[0]
    floor = next(
        floor for floor in layout["floors"] if floor["id"] == robot["floor"])
    return robot, floor


def _launch_setup(context, *_args, **_kwargs):
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    robot_id = LaunchConfiguration("robot").perform(context)
    robot, floor = _robot_context(root, robot_id)

    prefix = robot["frame_prefix"]
    namespace = robot["namespace"]
    surface_z = float(floor["surface_z"])

    bringup_cfg = _load(root / "config" / "bringup.yaml")["m2"]
    loc_cfg = _load(root / "config" / "localization.yaml")
    nav_cfg = _load(root / "config" / "navigation.yaml")
    fastlio_cfg = _load(root / "config" / "fastlio.yaml")["/**"]["ros__parameters"]
    open3d_cfg = _load(root / "config" / "open3d_loc.yaml")[
        "open3d_global_localization"]["ros__parameters"]
    wbc_cfg = _load(root / "config" / "wbc.yaml")["go2_piper_wbc"]["ros__parameters"]
    twist_cfg = _load(root / "config" / "twist_mux.yaml")["twist_mux"]["ros__parameters"]
    nav3d_cfg = _load(
        Path(get_package_share_directory("nav3d_ros2_bridge"))
        / "config" / "nav3d_bridge.yaml")["nav3d_bridge_node"]["ros__parameters"]

    floor_id = str(robot["floor"])
    default_map = root / "maps" / f"exp6_nav_{floor_id}.pcd"
    if not default_map.exists():
        default_map = root / nav_cfg["map"]["pcd_path"]
    map_path = Path(os.environ.get("EXP6_MAP_PCD", str(default_map)))
    base_height = float(loc_cfg["initial_pose"]["base_height_m"])
    spawn = robot["spawn"]
    local_grid_enabled = bool(nav_cfg["local_grid"]["enabled"])
    local_grid_override = LaunchConfiguration("local_grid").perform(context)
    if local_grid_override.lower() in ("true", "1", "yes"):
        local_grid_enabled = True

    fastlio = copy.deepcopy(fastlio_cfg)
    fastlio["use_sim_time"] = True
    fastlio["frame_prefix"] = prefix
    fastlio.setdefault("common", {})
    fastlio["common"]["lid_topic"] = f"{namespace}/livox/lidar"
    fastlio["common"]["imu_topic"] = f"{namespace}/livox/imu"

    open3d = copy.deepcopy(open3d_cfg)
    open3d.update({
        "use_sim_time": True,
        "map_path": str(map_path),
        "map_frame": "map",
        "odom_frame": prefix + loc_cfg["odom_frame"],
        "base_frame": prefix + loc_cfg["base_frame"],
        "odom_topic": f"{namespace}/{loc_cfg['odom_topic'].lstrip('/')}",
        "scan_topic": f"{namespace}/{loc_cfg['scan_topic'].lstrip('/')}",
        "initial_pose_topic": f"{namespace}/initialpose",
        "initial_pose": [
            float(spawn[0]), float(spawn[1]), surface_z + base_height,
            0.0, 0.0, math.degrees(float(spawn[3])),
        ],
        "publish_debug_clouds": False,
    })

    nav3d = copy.deepcopy(nav3d_cfg)
    nav3d.update({
        "use_sim_time": True,
        "frame_id": "map",
        "map.pcd_path": str(map_path),
        "map.pcd_loader": "builtin",
        "map.resolution": float(nav_cfg["planner"]["resolution"]),
        "map.occupancy_grid_min_z": surface_z + float(
            nav_cfg["map"]["occupancy_grid_min_z"]),
        "map.occupancy_grid_max_z": surface_z + float(
            nav_cfg["map"]["occupancy_grid_max_z"]),
        "planning.mode": nav_cfg["planner"]["mode"],
        "planning.traversability": nav_cfg["planner"]["traversability"],
        "planning.search_algorithm": nav_cfg["planner"]["search_algorithm"],
        "planning.ground_snap_radius_cells": int(
            nav_cfg["planner"]["ground_snap_radius_cells"]),
        "planning.ground_robot_radius": float(
            nav_cfg["planner"]["ground_robot_radius"]),
        "planning.inflation_radius": float(
            nav_cfg["planner"]["inflation_radius"]),
        "planning.use_octomap_map": bool(
            nav_cfg["planner"]["use_octomap_map"]),
        "local_grid.enabled": local_grid_enabled,
        "local_grid.resolution": float(nav_cfg["local_grid"]["resolution"]),
        "local_grid.ray_clearing.enabled": bool(
            nav_cfg["local_grid"]["ray_clearing"]),
        "local_grid.max_observation_age_sec": float(
            nav_cfg["local_grid"]["max_observation_age_sec"]),
        "safety.enabled": bool(nav_cfg["safety"]["enabled"]),
        "safety.local_replan_enabled": bool(
            nav_cfg["safety"]["local_replan_enabled"]),
        "safety.emergency_stop_horizon": float(
            nav_cfg["safety"]["emergency_stop_horizon"]),
        "safety.replan_cooldown_sec": float(
            nav_cfg["safety"]["replan_cooldown_sec"]),
        "controller.enabled": bool(nav_cfg["controller"]["enabled"]),
        "controller.control_dt": float(nav_cfg["controller"]["control_dt"]),
        "controller.max_speed": float(nav_cfg["controller"]["max_speed"]),
        "controller.max_yaw_rate": float(nav_cfg["controller"]["max_yaw_rate"]),
        "controller.goal_tolerance": float(nav_cfg["controller"]["goal_tolerance"]),
        "controller.motion_model": nav_cfg["controller"]["motion_model"],
        "controller.command_frame": nav_cfg["controller"]["command_frame"],
    })

    wbc = copy.deepcopy(wbc_cfg)
    wbc.update({
        "use_sim_time": True,
        "policy_path": str(
            Path(get_package_share_directory("go2_piper_wbc"))
            / "policy" / "policy.pt"),
    })

    guard_cfg = nav_cfg["localization_guard"]
    nav_skill = {
        "use_sim_time": True,
        "goal_timeout_s": float(nav_cfg["skill"]["goal_timeout_s"]),
        "localization_timeout_s": float(
            nav_cfg["skill"]["localization_timeout_s"]),
        "localization_confidence_min": float(
            nav_cfg["skill"]["localization_confidence_min"]),
        "localization_lost_grace_s": float(guard_cfg["lost_grace_s"]),
        "position_tolerance": float(
            nav_cfg["skill"]["arrival_position_tolerance_m"]),
        "yaw_tolerance": float(nav_cfg["skill"]["arrival_yaw_tolerance_rad"]),
        "goal_frame": "map",
        "nav3d_action": "nav3d/navigate_to_pose",
        "planning_z": float(floor["planning_z"]),
        "surface_z": surface_z,
        "expected_base_z": surface_z + base_height,
        "floor_z_tolerance_m": float(nav_cfg["skill"]["floor_z_tolerance_m"]),
        "max_localization_jump_m": float(guard_cfg["max_jump_m"]),
        "jump_grace_s": float(guard_cfg["grace_s"]),
        "jump_min_interval_s": float(guard_cfg["min_interval_s"]),
        "frame_prefix": prefix,
        "state_topic": "navigation/state",
        "run_id": LaunchConfiguration("run_id"),
        "test_id": os.environ.get("EXP6_TEST_ID", ""),
        "case": os.environ.get("EXP6_CASE", "m2_nav"),
        "seed": LaunchConfiguration("seed"),
        "logs_dir": str(Path(os.environ.get("EXP6_LOGS", root / "logs"))),
    }
    monitor = {
        "use_sim_time": True,
        "frame_prefix": prefix,
        "confidence_min": float(
            bringup_cfg["localization"]["confidence_min"]),
        "stable_seconds": float(
            bringup_cfg["localization"]["stable_seconds"]),
        "localization_timeout_s": float(
            nav_cfg["skill"]["localization_timeout_s"]),
        "ready_timeout_s": float(
            bringup_cfg["localization_ready_timeout_s"]),
        "run_id": LaunchConfiguration("run_id"),
        "test_id": os.environ.get("EXP6_TEST_ID", ""),
        "case": os.environ.get("EXP6_CASE", "m2_nav"),
        "seed": LaunchConfiguration("seed"),
        "logs_dir": str(Path(os.environ.get("EXP6_LOGS", root / "logs"))),
    }
    body_to_base = {
        "use_sim_time": True,
        "frame_prefix": prefix,
        "base_frame": loc_cfg["base_frame"],
        "body_frame": loc_cfg["body_frame"],
        "imu_frame": loc_cfg["imu_frame"],
    }
    loc_bootstrap = loc_cfg["initial_pose"]["bootstrap"]
    bootstrap = {
        "use_sim_time": True,
        "spawn_x": float(spawn[0]),
        "spawn_y": float(spawn[1]),
        "base_z": surface_z + base_height,
        "settle_seconds": float(loc_bootstrap["settle_seconds"]),
        "stable_seconds": float(loc_bootstrap["stable_seconds"]),
        "yaw_std_deg": float(loc_bootstrap["yaw_std_deg"]),
        "run_id": LaunchConfiguration("run_id"),
        "test_id": os.environ.get("EXP6_TEST_ID", ""),
        "case": os.environ.get("EXP6_CASE", "m2_nav"),
        "seed": LaunchConfiguration("seed"),
        "logs_dir": str(Path(os.environ.get("EXP6_LOGS", root / "logs"))),
    }

    m1_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory("exp6_bringup"))
            / "launch" / "exp6_m1.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "profile": "m2",
            "robot_filter": robot_id,
            "run_id": LaunchConfiguration("run_id"),
            "seed": LaunchConfiguration("seed"),
        }.items(),
    )

    nodes = [
        Node(
            package="exp6_navigation", executable="body_to_base",
            name="body_to_base", namespace=namespace,
            output="screen", parameters=[body_to_base]),
        *([Node(
            package="exp6_navigation", executable="initial_pose_bootstrap",
            name="initial_pose_bootstrap", namespace=namespace,
            output="screen", parameters=[bootstrap])]
          if bool(loc_bootstrap["enabled"]) else []),
        Node(
            package="fast_lio", executable="fastlio_mapping",
            name="fastlio_mapping", namespace=namespace, output="screen",
            parameters=[fastlio],
            remappings=[
                ("/Odometry", "Odometry"),
                ("/cloud_registered", "cloud_registered"),
                ("/cloud_registered_body", "cloud_registered_body"),
                ("/Laser_map", "Laser_map"),
                ("/path", "path"),
                ("/cloud_effected", "cloud_effected"),
            ]),
        Node(
            package="open3d_loc", executable="global_localization_node",
            name="open3d_global_localization", namespace=namespace,
            output="screen", parameters=[open3d],
            remappings=[
                ("/localization_3d", "localization_3d"),
                ("/localization_3d_confidence", "localization_3d_confidence"),
                ("/localization_3d_delay_ms", "localization_3d_delay_ms"),
                ("/baselink2map", "localization/baselink2map"),
                ("/odom2map", "localization/odom2map"),
                ("/map_3d", "localization/map_3d"),
                ("/submap", "localization/submap"),
                ("/scan2map", "localization/scan2map"),
            ]),
        Node(
            package="nav3d_ros2_bridge", executable="nav3d_bridge_node",
            name="nav3d_bridge_node", namespace=namespace, output="screen",
            parameters=[nav3d],
            remappings=[
                ("/nav3d/status", "nav3d/status"),
                ("/nav3d/trajectory", "nav3d/trajectory"),
                ("/nav3d/trajectory_marker", "nav3d/trajectory_marker"),
                ("/nav3d/start_marker", "nav3d/start_marker"),
                ("/nav3d/goal_marker", "nav3d/goal_marker"),
                ("/nav3d/occupied_grid", "nav3d/occupied_grid"),
                ("/nav3d/planning_occupied_markers",
                 "nav3d/planning_occupied_markers"),
                ("/nav3d/octomap", "nav3d/octomap"),
                ("/cmd_vel", "cmd_vel_nav3d"),
                ("/nav3d/local_pointcloud", "cloud_registered"),
                ("/nav3d/load_pcd_path", "nav3d/load_pcd_path"),
                ("/nav3d/start", "nav3d/start"),
                ("/nav3d/current_pose", "nav3d/current_pose"),
                ("/nav3d/goal", "nav3d/goal"),
                ("/nav3d/plan_path", "nav3d/plan_path"),
                ("/nav3d/navigate_to_pose", "nav3d/navigate_to_pose"),
                ("/clicked_point", "clicked_point"),
            ]),
        Node(
            package="twist_mux", executable="twist_mux", name="twist_mux",
            namespace=namespace, output="screen", parameters=[twist_cfg],
            remappings=[("cmd_vel_out", "cmd_vel")]),
        Node(
            package="go2_piper_wbc", executable="wbc_node",
            name="go2_piper_wbc", namespace=namespace, output="screen",
            parameters=[wbc],
            remappings=[
                ("/joint_states", "joint_states"),
                ("/imu/data", "imu/data"),
                ("/odom", "odom_world"),
                ("/cmd_vel", "cmd_vel"),
                ("/go2_piper/wbc/locomotion_enabled",
                 "wbc/locomotion_enabled"),
                ("/go2_piper/mission/state", "mission/state"),
                ("/go2_piper/wbc/ee_target", "wbc/ee_target"),
                ("/go2_piper/wbc/ee_velocity_body", "wbc/ee_velocity_body"),
                ("/go2_piper/policy_targets", "policy_targets"),
                ("/arm_position_controller/commands",
                 "arm_position_controller/commands"),
                ("/go2_piper/wbc/status", "wbc/status"),
                ("/go2_piper/wbc/assist_mode", "wbc/assist_mode"),
                ("/go2_piper/wbc/assist_cmd_vel", "wbc/assist_cmd_vel"),
            ]),
        Node(
            package="exp6_navigation", executable="navigate_server",
            name="navigate_server", namespace=namespace, output="screen",
            parameters=[nav_skill]),
        Node(
            package="exp6_navigation", executable="runtime_monitor",
            name="runtime_monitor", namespace=namespace, output="screen",
            parameters=[monitor]),
    ]
    return [m1_launch, *nodes]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument("local_grid", default_value="false"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        OpaqueFunction(function=_launch_setup),
    ])
