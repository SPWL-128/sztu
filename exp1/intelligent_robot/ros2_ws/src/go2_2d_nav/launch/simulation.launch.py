from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    paused = LaunchConfiguration('paused')
    safe_controller_startup = LaunchConfiguration('safe_controller_startup')
    controller_start_delay = LaunchConfiguration('controller_start_delay')
    controller_manager_timeout = LaunchConfiguration('controller_manager_timeout')
    world_init_z = LaunchConfiguration('world_init_z')
    start_lidar = LaunchConfiguration('start_lidar')
    min_ring = LaunchConfiguration('min_ring')
    max_ring = LaunchConfiguration('max_ring')

    default_world = PathJoinSubstitution(
        [FindPackageShare('go2_config'), 'worlds', 'indoor.world']
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('go2_config'), 'launch',
            'gazebo_velodyne.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': 'true',
            'use_slam': 'false',
            'start_ekf': 'false',
            'world': world,
            'gui': gui,
            'paused': paused,
            'safe_controller_startup': safe_controller_startup,
            'controller_start_delay': controller_start_delay,
            'controller_manager_timeout': controller_manager_timeout,
            'world_init_z': world_init_z,
            'rviz': 'false',
        }.items(),
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('go2_2d_nav'), 'launch', 'lidar.launch.py',
        ])),
        condition=IfCondition(start_lidar),
        launch_arguments={
            'use_sim_time': 'true',
            'min_ring': min_ring,
            'max_ring': max_ring,
        }.items(),
    )

    odom_bridge = Node(
        package='go2_2d_nav',
        executable='odom_tf_bridge.py',
        name='go2_2d_odom_tf_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=default_world,
            description='Absolute Gazebo Classic world path.'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo client.'),
        DeclareLaunchArgument(
            'paused', default_value='false',
            description='Keep Gazebo paused after controllers become active.'),
        DeclareLaunchArgument(
            'safe_controller_startup', default_value='true',
            description='Hold physics until all joint controllers are active.'),
        DeclareLaunchArgument(
            'controller_start_delay', default_value='0.0',
            description='Diagnostic delay before starting controllers.'),
        DeclareLaunchArgument(
            'controller_manager_timeout', default_value='60.0',
            description='Controller manager and service timeout.'),
        DeclareLaunchArgument(
            'world_init_z', default_value='0.45',
            description='Robot base spawn height above the world ground (metres).'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Convert /velodyne_points to the filtered /scan.'),
        DeclareLaunchArgument(
            'min_ring', default_value='7',
            description='Lowest retained VLP-16 ring for 2D scan conversion.'),
        DeclareLaunchArgument(
            'max_ring', default_value='9',
            description='Highest retained VLP-16 ring for 2D scan conversion.'),
        gazebo,
        odom_bridge,
        lidar,
    ])
