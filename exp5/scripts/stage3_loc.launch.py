#!/usr/bin/env python3
"""阶段3：启动 open3d-loc，并用场景配置覆盖 initial_pose。

关键点：open3d-loc 的包默认 initial_pose 是 [0,0,0,0,0,0]，
它假设机器狗在地图原点。阶段3 的狗出生在 (-5, 7)，必须用实际出生点初始化，
否则 ICP 会静默收敛到错误的局部极小。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _env_float(name, default):
    return float(os.environ.get(name, default))


def generate_launch_description():
    package_share = get_package_share_directory("open3d_loc")
    default_config = os.environ.get(
        "STAGE3_OPEN3D_CONFIG",
        "/home/spwl/week3/exp5/config/open3d_loc_stage3.yaml",
    )
    default_map = os.environ.get(
        "STAGE3_PCD",
        "/home/spwl/week3/exp5/reference/3D-Nav-ROS2/PCT_planner/rsc/pcd/building2_9.pcd",
    )

    map_path = LaunchConfiguration("map_path")
    config_file = LaunchConfiguration("config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    # 出生点只从 stage3_scene.env 来；这里的默认值仅用于单独手动启动。
    initial_pose = [
        _env_float("STAGE3_LOC_INIT_X", -5.0),
        _env_float("STAGE3_LOC_INIT_Y", 7.0),
        _env_float("STAGE3_LOC_INIT_Z", 0.45),
        0.0,
        0.0,
        _env_float("STAGE3_LOC_INIT_YAW_DEG", 0.0),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map_path",
                default_value=default_map,
                description="Absolute path to the PCD global map",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Stage3 open3d-loc parameter file",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the Gazebo clock",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Start the localization RViz configuration",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=os.path.join(package_share, "rviz", "localization.rviz"),
                description="RViz configuration file",
            ),
            Node(
                package="open3d_loc",
                executable="global_localization_node",
                name="open3d_global_localization",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "map_path": map_path,
                        "use_sim_time": use_sim_time,
                        "initial_pose": initial_pose,
                    },
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="open3d_localization_rviz",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                condition=IfCondition(rviz),
                output="screen",
            ),
        ]
    )
