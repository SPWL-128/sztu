from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    cloud_topic = LaunchConfiguration('cloud_topic')
    filtered_cloud_topic = LaunchConfiguration('filtered_cloud_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    min_ring = LaunchConfiguration('min_ring')
    max_ring = LaunchConfiguration('max_ring')
    params_file = PathJoinSubstitution(
        [FindPackageShare('go2_2d_nav'), 'config', 'velodyne_to_scan.yaml']
    )

    ring_filter = Node(
        package='go2_2d_nav',
        executable='velodyne_ring_filter.py',
        name='velodyne_ring_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': cloud_topic,
            'output_topic': filtered_cloud_topic,
            'min_ring': min_ring,
            'max_ring': max_ring,
        }],
    )

    converter = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('cloud_in', filtered_cloud_topic),
            ('scan', scan_topic),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock.'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/velodyne_points',
            description='Velodyne PointCloud2 input topic.'),
        DeclareLaunchArgument(
            'filtered_cloud_topic', default_value='/velodyne_points_2d',
            description='Ring-filtered PointCloud2 topic.'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='Filtered LaserScan output topic.'),
        DeclareLaunchArgument(
            'min_ring', default_value='7',
            description='Lowest retained VLP-16 ring (ring 0 is -15 degrees).'),
        DeclareLaunchArgument(
            'max_ring', default_value='9',
            description='Highest retained VLP-16 ring (ring 15 is +15 degrees).'),
        ring_filter,
        converter,
    ])
