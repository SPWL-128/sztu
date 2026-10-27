"""M2.2 CHAMP PoC: Go2+Piper with folded arm on a flat plane.

Gazebo starts paused.  The supervisor activates the controllers, unpauses and
publishes ``/poc/ready``; the acceptance driver only starts measuring after
that.  Global localization is out of scope here: the PoC uses the GPS-like
p3d ground-truth odometry solely for acceptance.
"""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _write_champ_params(root: Path, share: Path, out: Path, urdf: str) -> None:
    locomotion = yaml.safe_load(
        (root / "config" / "locomotion.yaml").read_text(encoding="utf-8"))
    gait = locomotion["champ"]["gait"]
    joints = yaml.safe_load(
        (share / "config" / "joints.yaml").read_text(encoding="utf-8"))
    links = yaml.safe_load(
        (share / "config" / "links.yaml").read_text(encoding="utf-8"))
    params = {
        "quadruped_controller_node": {"ros__parameters": {
            "use_sim_time": True,
            "gazebo": True,
            "publish_joint_control": True,
            "publish_joint_states": False,
            "publish_foot_contacts": False,
            "joint_controller_topic":
                "leg_joint_trajectory_controller/joint_trajectory",
            "loop_rate": 100.0,
            "urdf": urdf,
            **joints["/**"]["ros__parameters"],
            **links["/**"]["ros__parameters"],
            "gait": {
                "pantograph_leg": False,
                "max_linear_velocity_x": float(gait["max_linear_x"]),
                "max_linear_velocity_y": float(gait["max_linear_y"]),
                "max_angular_velocity_z": float(gait["max_angular_z"]),
                "com_x_translation": float(gait["com_x_translation"]),
                "swing_height": float(gait["swing_height"]),
                "stance_depth": 0.0,
                "stance_duration": float(gait["stance_duration"]),
                "swing_duration": float(gait.get("swing_duration", 0.25)),
                "nominal_height": float(gait["walking_height"]),
                "knee_orientation": str(gait["knee_orientation"]),
                "odom_scaler": float(gait["odom_scaler"]),
                "phase_offsets": [
                    float(v) for v in gait["phase_offsets"]],
                "adaptive_stance": bool(gait.get("adaptive_stance", False)),
                "target_step_length": float(gait.get("target_step_length", 0.05)),
                "min_stance_duration": float(
                    gait.get("min_stance_duration", 0.30)),
                "max_stance_duration": float(
                    gait.get("max_stance_duration", 1.20)),
                "stance_width_offset": float(
                    gait.get("stance_width_offset", 0.0)),
                "command_linear_scale": float(
                    gait.get("command_linear_scale", 1.0)),
            },
        }},
    }
    out.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("go2_piper_champ_poc"))
    gazebo_share = Path(get_package_share_directory("gazebo_ros"))
    root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
    generated = Path(os.environ.get(
        "EXP6_POC_GENERATED", root / "poc" / "champ_ws" / "generated"))
    generated.mkdir(parents=True, exist_ok=True)

    urdf_path = generated / "go2_piper_poc.urdf"
    leg_interface = os.environ.get("EXP6_POC_LEG_INTERFACE", "effort")
    controllers_name = (
        "controllers_position.yaml" if leg_interface == "position"
        else "controllers.yaml")
    locomotion_cfg = yaml.safe_load(
        (root / "config" / "locomotion.yaml").read_text(encoding="utf-8"))
    arm_mass_scale = float(locomotion_cfg["arm"].get("mass_scale", 1.0))
    subprocess.run([
        sys.executable, str(share / "scripts" / "build_model.py"),
        "--out", str(urdf_path),
        "--controllers", str(share / "config" / controllers_name),
        "--leg-interface", leg_interface,
        "--arm-mass-scale", str(arm_mass_scale),
    ], check=True)
    urdf = urdf_path.read_text(encoding="utf-8")
    champ_params = generated / "champ_params.yaml"
    _write_champ_params(root, share, champ_params, urdf)

    locomotion = yaml.safe_load(
        (root / "config" / "locomotion.yaml").read_text(encoding="utf-8"))
    arm_pose = [float(v) for v in locomotion["arm"]["navigation_arm_pose"]]
    heading = locomotion.get("heading_hold", {})

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / "launch" / "gzserver.launch.py")),
        launch_arguments={
            "world": str(share / "worlds" / "exp6_poc_flat.world"),
            "pause": "true",
            "verbose": "true",
        }.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / "launch" / "gzclient.launch.py")),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "robot_description": urdf,
        }],
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="go2_piper_spawn",
        output="screen",
        arguments=[
            "-entity", "go2_piper_poc",
            "-file", str(urdf_path),
            "-x", "0.0", "-y", "0.0", "-z", "0.35",
            "-timeout", "180",
        ],
    )

    def spawner(name: str) -> Node:
        return Node(
            package="controller_manager",
            executable="spawner",
            name=f"spawner_{name}",
            output="screen",
            arguments=[
                name,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "300",
                "--stopped",
            ],
        )

    champ = Node(
        package="champ_base",
        executable="quadruped_controller_node",
        name="quadruped_controller_node",
        output="screen",
        parameters=[str(champ_params)],
        remappings=[("/cmd_vel/smooth", "/cmd_vel_champ")],
    )

    heading_hold = Node(
        package="go2_piper_champ_poc",
        executable="heading_hold.py",
        name="heading_hold",
        output="screen",
        condition=IfCondition(LaunchConfiguration("heading_hold")),
        parameters=[{
            "input_topic": "/cmd_vel",
            "output_topic": "/cmd_vel_champ",
            "imu_topic": "/imu/data",
            "kp": float(heading.get("kp", 1.5)),
            "kd": float(heading.get("kd", 0.15)),
            "max_angular": float(heading.get("max_angular", 0.25)),
            "use_heading_ref": bool(heading.get("use_heading_ref", True)),
        }],
    )

    supervisor = Node(
        package="go2_piper_champ_poc",
        executable="poc_supervisor.py",
        name="poc_supervisor",
        output="screen",
        parameters=[{
            "controller_manager": "/controller_manager",
            "controllers": [
                "joint_state_broadcaster",
                "leg_joint_trajectory_controller",
                "arm_position_controller",
                "gripper_effort_controller",
            ],
            "arm_positions": arm_pose,
            "gripper_commands": [0.0, 0.0],
            "settle_sim_seconds": 3.0,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("heading_hold", default_value="true"),
        gzserver,
        gzclient,
        robot_state_publisher,
        TimerAction(period=2.0, actions=[spawn]),
        spawner("joint_state_broadcaster"),
        TimerAction(period=4.0, actions=[spawner("leg_joint_trajectory_controller")]),
        TimerAction(period=5.0, actions=[spawner("arm_position_controller")]),
        TimerAction(period=6.0, actions=[spawner("gripper_effort_controller")]),
        TimerAction(period=8.0, actions=[champ]),
        TimerAction(period=9.0, actions=[supervisor]),
        heading_hold,
    ])
