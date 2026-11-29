"""Start FAST-LIO2 against the existing A1 Gazebo sensors, independently of motion control."""
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('fast_lio'))
    default_map = Path.cwd() / 'maps' / ('fastlio_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.pcd')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('config_file', default_value=str(share / 'config/gazebo_a1.yaml')),
        DeclareLaunchArgument('lid_topic', default_value='/scan'),
        DeclareLaunchArgument('imu_topic', default_value='/livox/imu'),
        DeclareLaunchArgument('map_file_path', default_value=str(default_map)),
        DeclareLaunchArgument('save_map', default_value='true'),
        DeclareLaunchArgument('save_resolution', default_value='0.02',
                              description='Saved map voxel size in metres, independent of tracking'),
        Node(
            package='fast_lio', executable='fastlio_mapping', name='fast_lio', output='screen',
            parameters=[LaunchConfiguration('config_file'), {
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'common.lid_topic': LaunchConfiguration('lid_topic'),
                'common.imu_topic': LaunchConfiguration('imu_topic'),
                'map_file_path': LaunchConfiguration('map_file_path'),
                'pcd_save.pcd_save_en': ParameterValue(LaunchConfiguration('save_map'), value_type=bool),
                'pcd_save.resolution': ParameterValue(LaunchConfiguration('save_resolution'), value_type=float),
            }],
            remappings=[('map_save', '/fast_lio/save_map')],
        ),
        Node(
            package='rviz2', executable='rviz2', name='fast_lio_rviz', output='screen',
            arguments=['-d', str(share / 'rviz/gazebo_mapping.rviz')],
            parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
