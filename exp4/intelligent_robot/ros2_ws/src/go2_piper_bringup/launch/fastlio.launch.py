from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    default_config = os.path.join(
        share, "config", "fastlio_localization.yaml")
    fast_lio = Node(
        package="fast_lio", executable="fastlio_mapping",
        name="laserMapping", output="screen",
        parameters=[LaunchConfiguration("fast_lio_config"), {
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }],
    )
    camera_init2odom = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="camera_init2odom", output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "1",
                   "camera_init", "odom"],
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("fast_lio_config", default_value=default_config),
        fast_lio,
        camera_init2odom,
    ])
