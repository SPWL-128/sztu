"""M2 single-robot 3D navigation launch.

One Gazebo instance + one robot (selected by ``robot``).  All coordinates and
tunables come from config/*.yaml; this file only maps namespaces and topics.
The robot-specific parameter dicts are built inside an OpaqueFunction so the
``robot`` launch argument can select robot1/2/3 at launch time.
"""

from __future__ import annotations

import copy
from datetime import datetime
import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    TimerAction)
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
    run_id = LaunchConfiguration("run_id").perform(context)
    if not run_id:
        run_id = datetime.now().strftime("%Y%m%d-%H%M%S") + "-m2"
    stack_start_delay = float(
        LaunchConfiguration("stack_start_delay_s").perform(context))

    prefix = robot["frame_prefix"]
    namespace = robot["namespace"]
    surface_z = float(floor["surface_z"])

    bringup_cfg = _load(root / "config" / "bringup.yaml")["m2_2"]
    loc_cfg = _load(root / "config" / "localization.yaml")
    nav_cfg = _load(root / "config" / "navigation.yaml")
    fastlio_cfg = _load(root / "config" / "fastlio.yaml")["/**"]["ros__parameters"]
    open3d_cfg = _load(root / "config" / "open3d_loc.yaml")[
        "open3d_global_localization"]["ros__parameters"]
    twist_cfg = _load(root / "config" / "twist_mux.yaml")["twist_mux"]["ros__parameters"]
    nav3d_cfg = _load(
        Path(get_package_share_directory("nav3d_ros2_bridge"))
        / "config" / "nav3d_bridge.yaml")["nav3d_bridge_node"]["ros__parameters"]
    locomotion_cfg = _load(root / "config" / "locomotion.yaml")
    loco_share = Path(get_package_share_directory("exp6_locomotion"))
    wbc_share = Path(get_package_share_directory("go2_piper_wbc"))

    floor_id = str(robot["floor"])
    default_map = root / "maps" / f"exp6_nav_{floor_id}.pcd"
    if not default_map.exists():
        default_map = root / nav_cfg["map"]["pcd_path"]
    map_override = LaunchConfiguration("map_pcd").perform(context)
    if map_override:
        map_path = Path(map_override)
    else:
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
    assume_child = LaunchConfiguration(
        "assume_odom_child_is_base").perform(context).lower()
    if assume_child in ("true", "false"):
        open3d["assume_odom_child_is_base"] = assume_child == "true"

    # M2.3 bounded A/B knobs.  The default "config" keeps
    # config/open3d_loc.yaml; any other value overrides one variable per run.
    def _float_override(arg_name: str, key: str) -> None:
        raw = LaunchConfiguration(arg_name).perform(context)
        if raw and raw.lower() != "config":
            open3d[key] = float(raw)

    def _int_override(arg_name: str, key: str) -> None:
        raw = LaunchConfiguration(arg_name).perform(context)
        if raw and raw.lower() != "config":
            open3d[key] = int(raw)

    def _bool_override(arg_name: str, key: str) -> None:
        raw = LaunchConfiguration(arg_name).perform(context).lower()
        if raw in ("true", "false"):
            open3d[key] = raw == "true"

    _int_override("tracking_icp_method", "tracking_icp_method")
    _bool_override("planar_mode", "planar_mode")
    _float_override("submap_update_distance", "submap_update_distance")
    _float_override(
        "tracking_correspondence_multiplier",
        "tracking_correspondence_multiplier")
    _float_override("tracking_fitness_threshold", "tracking_fitness_threshold")
    _float_override("max_tracking_correction_m", "max_tracking_correction_m")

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
        "planning.ground_support_depth_cells": int(
            nav_cfg["planner"]["ground_support_depth_cells"]),
        "planning.ground_support_xy_radius_cells": int(
            nav_cfg["planner"]["ground_support_xy_radius_cells"]),
        "planning.ground_floor_z": surface_z,
        "planning.ground_floor_tolerance": float(
            nav_cfg["planner"]["ground_floor_tolerance"]),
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
        "controller.max_speed": float(
            locomotion_cfg["champ"]["demo_max_linear_x"]),
        "controller.max_yaw_rate": float(nav_cfg["controller"]["max_yaw_rate"]),
        "controller.goal_tolerance": float(nav_cfg["controller"]["goal_tolerance"]),
        "controller.motion_model": nav_cfg["controller"]["motion_model"],
        "controller.command_frame": nav_cfg["controller"]["command_frame"],
    })

    guard_cfg = nav_cfg["localization_guard"]
    nav_skill = {
        "use_sim_time": True,
        "goal_timeout_s": float(nav_cfg["skill"]["goal_timeout_s"]),
        "localization_timeout_s": float(
            nav_cfg["skill"]["localization_timeout_s"]),
        "localization_confidence_min": float(
            nav_cfg["skill"]["localization_confidence_min"]),
        "localization_status_topic": nav_cfg["skill"][
            "localization_status_topic"],
        "status_timeout_s": float(
            nav_cfg["skill"]["localization_status_timeout_s"]),
        "locomotion_ready_topic": nav_cfg["skill"]["locomotion_ready_topic"],
        "locomotion_status_topic": nav_cfg["skill"][
            "locomotion_status_topic"],
        "locomotion_timeout_s": float(
            nav_cfg["skill"]["locomotion_timeout_s"]),
        "locomotion_lost_grace_s": float(
            nav_cfg["skill"]["locomotion_lost_grace_s"]),
        "require_locomotion_ready": bool(
            nav_cfg["skill"]["require_locomotion_ready"]),
        "allow_degraded_tracking": bool(
            nav_cfg["skill"]["allow_degraded_tracking"]),
        "max_localization_resumes": int(
            nav_cfg["skill"]["max_localization_resumes"]),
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
        "run_id": run_id,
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
        "localization_status_topic": nav_cfg["skill"][
            "localization_status_topic"],
        "status_timeout_s": float(
            nav_cfg["skill"]["localization_status_timeout_s"]),
        "locomotion_ready_topic": nav_cfg["skill"]["locomotion_ready_topic"],
        "locomotion_status_topic": nav_cfg["skill"][
            "locomotion_status_topic"],
        "locomotion_timeout_s": float(
            nav_cfg["skill"]["locomotion_timeout_s"]),
        "initial_pose_topic": "initialpose",
        "require_initial_pose": bool(
            loc_cfg["initial_pose"]["bootstrap"]["enabled"]),
        "allow_degraded_motion": bool(
            nav_cfg["skill"]["allow_degraded_tracking"]),
        "localization_timeout_s": float(
            nav_cfg["skill"]["localization_timeout_s"]),
        "ready_timeout_s": float(
            bringup_cfg["localization_ready_timeout_s"]),
        "run_id": run_id,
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
        "run_id": run_id,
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
            "profile": "m2_2",
            "robot_filter": robot_id,
            "run_id": run_id,
            "seed": LaunchConfiguration("seed"),
        }.items(),
    )

    bootstrap_node = (
        Node(
            package="exp6_navigation", executable="initial_pose_bootstrap",
            name="initial_pose_bootstrap", namespace=namespace,
            output="screen", parameters=[bootstrap])
        if bool(loc_bootstrap["enabled"]) else None)
    fastlio_node = Node(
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
        ])
    open3d_node = Node(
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
        ])
    nodes = [
        Node(
            package="exp6_navigation", executable="body_to_base",
            name="body_to_base", namespace=namespace,
            output="screen", parameters=[body_to_base]),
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
            package="exp6_locomotion", executable="heading_hold",
            name="heading_hold", namespace=namespace, output="screen",
            parameters=[{
                "input_topic": "cmd_vel",
                "output_topic": "cmd_vel_champ",
                "imu_topic": "imu/data",
                "enable_topic": "wbc/locomotion_enabled",
                "use_heading_ref": bool(
                    locomotion_cfg["heading_hold"].get("use_heading_ref", True)),
                "invert_linear": bool(
                    locomotion_cfg["heading_hold"].get("invert_linear", False)),
                "kp": float(locomotion_cfg["heading_hold"].get("kp", 0.3)),
                "kd": float(locomotion_cfg["heading_hold"].get("kd", 0.10)),
                "max_angular": float(
                    locomotion_cfg["heading_hold"].get("max_angular", 0.05)),
            }]),
        Node(
            package="exp6_locomotion", executable="champ_supervisor",
            name="champ_supervisor", namespace=namespace, output="screen",
            parameters=[{
                "robot_id": robot_id,
                "urdf_topic": "robot_description",
                "controller_manager": namespace + "/controller_manager",
                "controllers": bringup_cfg.get(
                    "controllers",
                    ["joint_state_broadcaster", "go2_piper_pd_controller",
                     "arm_position_controller"]),
                "gait_config": str(root / "config" / "locomotion.yaml"),
                "joints_map": str(loco_share / "config" / "champ_joints.yaml"),
                "links_map": str(loco_share / "config" / "champ_links.yaml"),
                "logs_dir": str(Path(os.environ.get("EXP6_LOGS", root / "logs"))),
                "run_id": run_id,
                "ready_topic": "locomotion/ready",
                "status_topic": "wbc/status",
                "locomotion_status_topic": "locomotion/status",
                "enabled_topic": "wbc/locomotion_enabled",
                "command_topic": "cmd_vel_champ",
                "joint_controller_topic":
                    "leg_joint_trajectory_controller/joint_trajectory",
                # Let the JTC settle in the startup pose before switching to
                # CHAMP, matching the verified PoC ordering.
                "champ_start_delay_s": 4.0,
            }]),
        Node(
            package="exp6_navigation", executable="navigate_server",
            name="navigate_server", namespace=namespace, output="screen",
            parameters=[nav_skill]),
        Node(
            package="exp6_navigation", executable="runtime_monitor",
            name="runtime_monitor", namespace=namespace, output="screen",
            parameters=[monitor]),
    ]
    sensor_nodes = [fastlio_node, open3d_node]
    if bootstrap_node is not None:
        sensor_nodes.append(bootstrap_node)
    # FAST-LIO must not initialize while the robot is still dropping/raising
    # its arm: the IMU init would integrate that transient and the odometry
    # diverges.  Start the sensor/localization stack after the bring-up settle;
    # M2_READY remains the real readiness gate.
    return [
        m1_launch,
        *nodes,
        TimerAction(period=stack_start_delay, actions=sensor_nodes),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument("local_grid", default_value="false"),
        DeclareLaunchArgument(
            "run_id", default_value=os.environ.get("EXP6_RUN_ID", "")),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("map_pcd", default_value=""),
        DeclareLaunchArgument(
            "assume_odom_child_is_base", default_value="config"),
        DeclareLaunchArgument(
            "tracking_icp_method", default_value="config"),
        DeclareLaunchArgument("planar_mode", default_value="config"),
        DeclareLaunchArgument(
            "submap_update_distance", default_value="config"),
        DeclareLaunchArgument(
            "tracking_correspondence_multiplier", default_value="config"),
        DeclareLaunchArgument(
            "tracking_fitness_threshold", default_value="config"),
        DeclareLaunchArgument(
            "max_tracking_correction_m", default_value="config"),
        DeclareLaunchArgument("stack_start_delay_s", default_value="25.0"),
        OpaqueFunction(function=_launch_setup),
    ])
