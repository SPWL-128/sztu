# Copyright (c) 2025-2026, Junjie Zhu.
#
# Gazebo Sim (Fortress, DART physics) variant of the WBC deployment for
# head-to-head comparison against the Gazebo Classic (ODE) teleop_test.
# Sensor topics (/imu/data, /odom) are bridged/synthesised from gz.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import json
import os


WBC_JOINT_ORDER = [
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
]


def generate_launch_description():
    gz_sim_share = get_package_share_directory("ros_gz_sim")
    bringup_share = get_package_share_directory("go2_piper_bringup")
    description_share = get_package_share_directory("go2_piper_description")
    # src paths (Sim variant SDF + world live in src; no rebuild needed)
    world = os.path.join(bringup_share, "worlds", "gz_wbc.world")
    sdf = os.path.join(description_share, "urdf", "go2_piper_ros2_gz.sdf")
    physics_urdf = os.path.join(description_share, "urdf", "go2_piper_ros2_gz.urdf")
    startup_pose = json.load(open(
        os.path.join(description_share, "config", "startup_pose.json"), encoding="utf-8"))
    startup_target = [startup_pose[name] for name in WBC_JOINT_ORDER]
    physics_description = open(physics_urdf, encoding="utf-8").read()
    wbc_cfg = os.path.join(get_package_share_directory("go2_piper_wbc"), "config", "wbc.yaml")

    gui = LaunchConfiguration("gui")
    world_cfg = LaunchConfiguration("world")
    start_paused = LaunchConfiguration("start_paused")
    enable_policy = LaunchConfiguration("enable_policy")
    trace_path = LaunchConfiguration("trace_path")
    trace_max_samples = LaunchConfiguration("trace_max_samples")
    yaw_compensation_enabled = LaunchConfiguration("yaw_compensation_enabled")

    gz_args = PythonExpression([
        "'-s ' + ('' if '", start_paused, "' == 'true' else '-r ') + '", world, "'"
    ])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": gz_args,
            "gz_version": "6",
            "gui": gui,
        }.items())

    state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": physics_description, "use_sim_time": True}],
        output="screen")

    def controller_spawner(name):
        return Node(
            package="controller_manager", executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "30",
                       "--service-call-timeout", "30", "--switch-timeout", "30"],
            output="screen")

    bridge_clock = ExecuteProcess(
        cmd=["ros2", "run", "ros_gz_bridge", "parameter_bridge",
             "/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock"],
        output="screen")
    bridge_imu = ExecuteProcess(
        cmd=["ros2", "run", "ros_gz_bridge", "parameter_bridge",
             "/world/gz_wbc_world/model/go2_piper/link/base/sensor/base_imu/imu@sensor_msgs/msg/Imu@gz.msgs.IMU",
             "--ros-args",
             "-r", "/world/gz_wbc_world/model/go2_piper/link/base/sensor/base_imu/imu:=/imu/data"],
        output="screen")

    spawn = ExecuteProcess(
        cmd=["ros2", "run", "ros_gz_sim", "create",
             "-entity", "go2_piper", "-file", sdf,
             "-x", "0.0", "-y", "0.0", "-z", "0.26", "-Y", "0.0"],
        output="screen")

    unpause = ExecuteProcess(
        cmd=["ign", "service", "-s", "/world/gz_wbc_world/control",
             "--reqtype", "ignition.msgs.WorldControl",
             "--reptype", "ignition.msgs.Boolean",
             "--timeout", "1000",
             "-r", "pause: false"],
        condition=IfCondition(start_paused),
        output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value=world),
        DeclareLaunchArgument("start_paused", default_value="true"),
        DeclareLaunchArgument("enable_policy", default_value="true"),
        DeclareLaunchArgument("trace_path", default_value=""),
        DeclareLaunchArgument("trace_max_samples", default_value="1000"),
        DeclareLaunchArgument("yaw_compensation_enabled", default_value="true"),
        gz_sim, state_publisher,
        # spawn after gz server is up
        TimerAction(period=8.0, actions=[spawn]),
        TimerAction(period=12.0, actions=[controller_spawner("joint_state_broadcaster")]),
        TimerAction(period=14.0, actions=[controller_spawner("go2_piper_pd_controller")]),
        TimerAction(period=16.0, actions=[controller_spawner("arm_position_controller")]),
        TimerAction(period=10.0, actions=[bridge_clock, bridge_imu]),
        TimerAction(period=10.0, actions=[Node(package="go2_piper_bringup", executable="gz_odom", output="screen")]),
        TimerAction(period=12.0, actions=[Node(package="go2_piper_bringup", executable="odom_tf", output="screen")]),
        TimerAction(period=18.0, actions=[Node(
            package="go2_piper_wbc", executable="wbc_node",
            parameters=[wbc_cfg, {"use_sim_time": True,
                                  "enable_policy": enable_policy,
                                  "trace_path": trace_path,
                                  "trace_max_samples": trace_max_samples,
                                  "yaw_compensation_enabled": yaw_compensation_enabled,
                                  "startup_target": startup_target}],
            output="screen")]),
        # Start Gazebo Sim paused so the model does not spend several seconds
        # falling before the effort controller claims the leg joints.
        TimerAction(period=19.0, actions=[unpause]),
    ])
