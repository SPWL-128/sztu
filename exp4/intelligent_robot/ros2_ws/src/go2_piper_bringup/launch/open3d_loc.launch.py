from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    default_config = os.path.join(share, "config", "open3d_loc_sim.yaml")
    open3d = Node(
        package="open3d_loc", executable="global_localization_node",
        name="open3d_global_localization", output="screen",
        parameters=[LaunchConfiguration("open3d_config"), {
            "map_path": LaunchConfiguration("map_path"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }],
    )
    body2base = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="body2base", output="screen",
        arguments=[
            "--x", "-0.0835", "--y", "-0.02329", "--z", "-0.2499",
            "--yaw", "0", "--pitch", "-0.785398", "--roll", "0",
            "--frame-id", "body", "--child-frame-id", "base",
        ],
    )
    odom_relay = Node(
        package="go2_piper_bringup", executable="odom_relay",
        name="open3d_odom_relay", output="screen",
        condition=IfCondition(LaunchConfiguration("relay_odom")),
        parameters=[{
            "input_topic": LaunchConfiguration("odom_topic"),
            "output_topic": "/odom",
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "enabled": LaunchConfiguration("relay_odom"),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "map_path",
            default_value=os.path.join(get_package_share_directory("go2_piper_bringup"), "maps", "go2_course1_map.pcd")),
        DeclareLaunchArgument("open3d_config", default_value=default_config),
        # /odom is Gazebo world -> base and is consumed by WBC/arm control.
        # FAST-LIO /Odometry is camera_init -> body: publishing both on /odom
        # makes the controller alternate between unrelated poses.
        DeclareLaunchArgument("relay_odom", default_value="false"),
        DeclareLaunchArgument("odom_topic", default_value="/Odometry"),
        open3d,
        body2base,
        odom_relay,
    ])
