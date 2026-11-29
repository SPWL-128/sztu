from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    start_lidar = LaunchConfiguration('start_lidar')

    default_params = PathJoinSubstitution(
        [FindPackageShare('go2_2d_nav'), 'config', 'slam_toolbox.yaml']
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

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_mapping',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock.'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='slam_toolbox parameter file.'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz.'),
        DeclareLaunchArgument(
            'start_lidar', default_value='false',
            description='Start Velodyne conversion here (leave false when simulation.launch.py is used).'),
        lidar,
        slam,
        rviz_node,
    ])
