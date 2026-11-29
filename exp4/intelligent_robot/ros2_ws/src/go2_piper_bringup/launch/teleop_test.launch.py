from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    world = os.path.join(share, "worlds", "manual_grasp.world")
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "simulation.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "mode": "physics",
            "enable_policy": "true",
            # Keep manual visualization on the same corrected 4000-finetune
            # deployment path that passed the Floor1 navigation/grasp gates.
            "enable_demo_trot": "true",
            "contact_trot_blend": "1.0",
            "world": world,
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        simulation,
    ])
