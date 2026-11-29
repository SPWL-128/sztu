from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    start_lidar = LaunchConfiguration('start_lidar')

    default_params = PathJoinSubstitution(
        [FindPackageShare('go2_2d_nav'), 'config', 'nav2.yaml']
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('nav2_bringup'), 'rviz', 'nav2_default_view.rviz']
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('go2_2d_nav'), 'launch', 'lidar.launch.py',
        ])),
        condition=IfCondition(start_lidar),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py',
        ])),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'slam': 'False',
            'use_namespace': 'False',
            'use_composition': 'False',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_navigation',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', description='Absolute path to a saved occupancy map YAML file.'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 parameter file.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock.'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz.'),
        DeclareLaunchArgument(
            'start_lidar', default_value='false',
            description='Start Velodyne conversion here (leave false when simulation.launch.py is used).'),
        lidar,
        nav2,
        rviz_node,
    ])
