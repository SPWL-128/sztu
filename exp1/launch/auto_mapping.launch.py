"""实验一：自动建图（SLAM + Nav2 导航式驱动）。

用途：在无人手动遥控的情况下，用 Nav2 在 SLAM 实时地图上规划路径、
驱动 Go2 走遍房间，同时 slam_toolbox 在线建图。

包含：
  1) simulation.launch.py（Gazebo + CHAMP + 激光转换 + 里程计桥）
  2) nav2_bringup bringup_launch.py，slam:=True（启动 slam_toolbox + 完整 Nav2）
  3) rviz2
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

EXP1_ROOT = '/home/spwl/week3/exp1'
PARAMS = os.path.join(EXP1_ROOT, 'config', 'auto_mapping_params.yaml')


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                '/home/spwl/week3/exp1/intelligent_robot/ros2_ws/src/'
                'go2_2d_nav/launch',
                'simulation.launch.py')),
        launch_arguments={'gui': gui}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/opt/ros/humble/share/nav2_bringup/launch/bringup_launch.py'),
        launch_arguments={
            'map': '',
            'params_file': PARAMS,
            'use_sim_time': 'true',
            'autostart': 'true',
            'slam': 'True',
            'use_namespace': 'False',
            'use_composition': 'False',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_auto_mapping',
        output='screen',
        arguments=['-d', '/opt/ros/humble/share/nav2_bringup/rviz/'
                         'nav2_default_view.rviz'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        simulation,
        nav2,
        rviz_node,
    ])
