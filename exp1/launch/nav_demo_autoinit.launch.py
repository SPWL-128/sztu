"""实验一拓展：一键定位导航 + 自动初始位姿。

在 nav_demo 基础上，附加自动设置 AMCL 初始位姿的节点。
用法:
  ros2 launch launch/nav_demo_autoinit.launch.py map:=.../my_map.yaml
  ros2 launch launch/nav_demo_autoinit.launch.py x:=0.0 y:=0.0 yaw:=0.0
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

EXP1_ROOT = '/home/spwl/week3/exp1'


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    nav_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(EXP1_ROOT, 'launch', 'nav_demo.launch.py')),
        launch_arguments={
            'map': map_file,
            'gui': gui,
            'rviz': rviz,
        }.items(),
    )

    script = os.path.join(EXP1_ROOT, 'scripts', 'amcl_initial_pose_node.py')
    auto_init = ExecuteProcess(
        cmd=['python3', script, '--ros-args',
             '-p', ['x:=', x], '-p', ['y:=', y], '-p', ['yaw:=', yaw],
             '-p', 'delay:=25.0', '-p', 'repeat:=8', '-p', 'cov:=0.25',
             '-p', 'use_sim_time:=true'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(EXP1_ROOT, 'maps',
                                              'my_map.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        nav_demo,
        auto_init,
    ])
