from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Joint controllers hold their initial standing targets on activation.
    # junior_ctrl is the sole MotorCmd publisher once it starts.
    return LaunchDescription([
        DeclareLaunchArgument('rname', default_value='a1'),
        Node(
            package='unitree_controller',
            executable='controller_startup.py',
            arguments=['--robot', LaunchConfiguration('rname'), '--timeout', '120'],
            output='screen',
        ),
    ])
