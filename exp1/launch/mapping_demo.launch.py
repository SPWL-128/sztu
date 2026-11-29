"""实验一：一键建图演示（仿真 + slam_toolbox + RViz）。

用法:
  ros2 launch launch/mapping_demo.launch.py            # 带 Gazebo/RViz 界面
  ros2 launch launch/mapping_demo.launch.py gui:=false # 无界面

启动后另开终端用键盘控制机器狗走一圈:
  ros2 run champ_teleop champ_teleop.py --ros-args -p cmd_vel_topic:=/cmd_vel
走完保存地图:
  ros2 run nav2_map_server map_saver_cli -f /home/spwl/week3/exp1/maps/my_map -t /map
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

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SRC, 'simulation.launch.py')),
        launch_arguments={'gui': gui}.items(),
    )
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SRC, 'mapping.launch.py')),
        launch_arguments={'rviz': rviz, 'start_lidar': 'false'}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        simulation,
        mapping,
    ])
