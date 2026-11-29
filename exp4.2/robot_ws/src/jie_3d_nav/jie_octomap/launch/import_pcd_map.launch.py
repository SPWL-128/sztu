"""Original jie PCD importer GUI plus A1-aware OctoPlanner; gui:=false is headless."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('jie_octomap')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value='', description='Optional initial PCD; otherwise select it in the GUI'),
        DeclareLaunchArgument('resolution', default_value='0.1'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('publish_traversable', default_value=LaunchConfiguration('gui')),
        DeclareLaunchArgument('voxel_downsample_m', default_value='0.0'),
        DeclareLaunchArgument('min_points_per_voxel', default_value='1'),
        DeclareLaunchArgument('min_cluster_voxels', default_value='1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('path_topic', default_value='/planned_path',
                             description='Global nav_msgs/Path output; use /pct_path to replace the PCT publisher'),
        DeclareLaunchArgument('planner_config', default_value=share+'/config/quadruped.yaml'),
        Node(package='jie_octomap', executable='pcd_to_octomap_node', name='pcd_to_octomap', output='screen',
             parameters=[{'pcd_file': LaunchConfiguration('map_path'), 'frame_id': 'map',
                          'resolution': ParameterValue(LaunchConfiguration('resolution'), value_type=float),
                          'voxel_downsample_m': ParameterValue(LaunchConfiguration('voxel_downsample_m'), value_type=float),
                          'min_points_per_voxel': ParameterValue(LaunchConfiguration('min_points_per_voxel'), value_type=int),
                          'min_cluster_voxels': ParameterValue(LaunchConfiguration('min_cluster_voxels'), value_type=int),
                          'use_sim_time': sim}]),
        Node(package='octo_planner', executable='jie_path_node', name='jie_path_node',
             output='screen', parameters=[LaunchConfiguration('planner_config'),
                 {'use_sim_time': sim, 'path_topic': LaunchConfiguration('path_topic'),
                  'publish_traversable': ParameterValue(LaunchConfiguration('publish_traversable'), value_type=bool)}]),
        Node(package='jie_octomap', executable='octomap_to_occupied_markers_node', output='screen',
             parameters=[{'use_sim_time': sim}]),
        Node(package='jie_octomap', executable='map_package_manager', output='screen',
             condition=IfCondition(LaunchConfiguration('gui')), parameters=[{'use_sim_time': sim}]),
        Node(package='jie_octomap', executable='pcd_map_import_gui', output='screen',
             condition=IfCondition(LaunchConfiguration('gui')),
             parameters=[LaunchConfiguration('planner_config'), {'use_sim_time': sim,
                 'initial_pcd': LaunchConfiguration('map_path'),
                 'resolution': ParameterValue(LaunchConfiguration('resolution'), value_type=float),
                 'min_points_per_voxel': ParameterValue(LaunchConfiguration('min_points_per_voxel'), value_type=int),
                 'min_cluster_voxels': ParameterValue(LaunchConfiguration('min_cluster_voxels'), value_type=int)}],
             remappings=[('/planned_path', LaunchConfiguration('path_topic'))]),
    ])
