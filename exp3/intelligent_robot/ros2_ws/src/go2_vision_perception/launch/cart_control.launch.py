from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package="go2_vision_perception",
            executable="cart_command_guard.py",
            name="cart_command_guard",
            output="screen",
            parameters=[{
                "input_topic": "/cart/cmd_vel_keyboard",
                "output_topic": "/cart/cmd_vel",
                "command_timeout": 0.20,
                "check_rate": 30.0,
            }],
        ),
    ])
