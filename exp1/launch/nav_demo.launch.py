"""实验一：一键定位导航演示（仿真 + AMCL + Nav2 + RViz）。

用法:
  ros2 launch launch/nav_demo.launch.py map:=/home/spwl/week3/exp1/maps/my_map.yaml

启动后：
  - 若初始位姿未自动设定，可在 RViz 用 2D Pose Estimate；或用
    python3 scripts/set_initial_pose.py 0 0 0
  - 在 RViz 用 Nav2 Goal 发目标点，或用
    python3 scripts/nav_goal_sequence.py "x y yaw"
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SRC = '/home/spwl/week3/exp1/intelligent_robot/ros2_ws/src/go2_2d_nav/launch'


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SRC, 'simulation.launch.py')),
        launch_arguments={'gui': gui}.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SRC, 'navigation.launch.py')),
        launch_arguments={
            'map': map_file,
            'rviz': rviz,
            'start_lidar': 'false',
            'params_file': params_file,
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'map',
            default_value='/home/spwl/week3/exp1/maps/my_map.yaml'),
        DeclareLaunchArgument(
            'params_file',
            default_value='/home/spwl/week3/exp1/intelligent_robot/ros2_ws/'
                           'src/go2_2d_nav/config/nav2.yaml'),
        simulation,
        navigation,
    ])
