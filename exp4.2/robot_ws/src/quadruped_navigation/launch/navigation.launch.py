from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=get_package_share_directory('quadruped_navigation')
    loc=get_package_share_directory('open3d_loc')
    octo=get_package_share_directory('jie_octomap')
    sim=LaunchConfiguration('use_sim_time');path=LaunchConfiguration('map_path')
    geometry=LaunchConfiguration('geometry_config');config=LaunchConfiguration('config_file')
    planner=LaunchConfiguration('local_planner')
    use_ego=IfCondition(PythonExpression(["'",planner,"' == 'ego'"]))
    use_scan=IfCondition(PythonExpression(["'",planner,"' == 'scan'"]))
    return LaunchDescription([
        DeclareLaunchArgument('map_path',description='Absolute PCD path, shared by localization and OctoMap'),
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('localization',default_value='true',description='Launch FAST-LIO and Open3D localization'),
        DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('map_gui',default_value='false',description='Open the original jie PCD importer and 3D goal picker'),
        DeclareLaunchArgument('publish_cmd_vel',default_value='true'),
        DeclareLaunchArgument('local_planner',default_value='ego',description='ego or scan'),
        DeclareLaunchArgument('cmd_vel_topic',default_value='/cmd_vel'),
        DeclareLaunchArgument('config_file',default_value=share+'/config/navigation.yaml'),
        DeclareLaunchArgument('localization_config',default_value=loc+'/config/open3d_loc.yaml'),
        DeclareLaunchArgument('geometry_config',default_value=octo+'/config/quadruped.yaml'),
        # Keep child arguments (especially rviz=false) out of the parent scope.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(loc+'/launch/fast_lio_localization.launch.py'),
            condition=IfCondition(LaunchConfiguration('localization')),
            launch_arguments={'map_path':path,'use_sim_time':sim,'rviz':'false',
                              'localization_config':LaunchConfiguration('localization_config')}.items())]),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(octo+'/launch/import_pcd_map.launch.py'),
            launch_arguments={'map_path':path,'use_sim_time':sim,'planner_config':geometry,
                              'gui':LaunchConfiguration('map_gui')}.items())]),
        Node(package='ego_planner',executable='ego_planner_node',name='ego_planner_node',output='screen',
             condition=use_ego,
             parameters=[config,geometry,{'use_sim_time':ParameterValue(sim,value_type=bool)}],
             remappings=[('odom_world','/navigation/odometry'),('grid_map/odom','/navigation/odometry'),
                         ('grid_map/cloud','/cloud_registered'),('planning/bspline','/navigation/bspline')]),
        Node(package='exp4_nav_ext',executable='scan_planner_node',name='scan_planner',output='screen',
             condition=use_scan,
             parameters=[config,{'use_sim_time':ParameterValue(sim,value_type=bool)}]),
        Node(package='quadruped_navigation',executable='navigation_coordinator.py',name='navigation_coordinator',output='screen',
             parameters=[config,{'use_sim_time':ParameterValue(sim,value_type=bool),
                 'publish_cmd_vel':ParameterValue(LaunchConfiguration('publish_cmd_vel'),value_type=bool),
                 'cmd_vel_topic':LaunchConfiguration('cmd_vel_topic')}]),
        Node(package='rviz2',executable='rviz2',arguments=['-d',share+'/rviz/navigation.rviz'],
             parameters=[{'use_sim_time':ParameterValue(sim,value_type=bool)}],condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
