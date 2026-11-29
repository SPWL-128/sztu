from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "simulation.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"), "mode": "physics",
            "enable_policy": LaunchConfiguration("enable_policy"),
            "enable_demo_trot": LaunchConfiguration("enable_contact_trot"),
            "contact_trot_blend": LaunchConfiguration("contact_trot_blend"),
            "contact_turn_blend": LaunchConfiguration("contact_turn_blend"),
            "contact_stance_blend": "1.0",
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
            "trace_path": LaunchConfiguration("trace_path"),
            "trace_max_samples": LaunchConfiguration("trace_max_samples"),
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("duration", default_value="60.0"),
        DeclareLaunchArgument("enable_policy", default_value="true"),
        DeclareLaunchArgument("enable_contact_trot", default_value="false"),
        DeclareLaunchArgument("contact_trot_blend", default_value="0.5"),
        DeclareLaunchArgument("contact_turn_blend", default_value="1.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("trace_path", default_value=""),
        DeclareLaunchArgument("trace_max_samples", default_value="1000"),
        DeclareLaunchArgument("exercise_commands", default_value="false"),
        DeclareLaunchArgument("response_command_x", default_value="0.0"),
        DeclareLaunchArgument("response_command_yaw", default_value="0.0"),
        DeclareLaunchArgument("response_arm_body_forward", default_value="0.0"),
        DeclareLaunchArgument("response_arm_body_lateral", default_value="0.0"),
        DeclareLaunchArgument("response_arm_world_z", default_value="0.58"),
        DeclareLaunchArgument("response_start", default_value="2.0"),
        DeclareLaunchArgument("response_duration", default_value="5.0"),
        simulation,
        TimerAction(period=5.0, actions=[Node(
            package="go2_piper_mission", executable="wbc_gate",
            parameters=[{
                "duration": LaunchConfiguration("duration"),
                "exercise_commands": LaunchConfiguration("exercise_commands"),
                "response_command_x": LaunchConfiguration("response_command_x"),
                "response_command_yaw": LaunchConfiguration("response_command_yaw"),
                "response_arm_body_forward": LaunchConfiguration(
                    "response_arm_body_forward"),
                "response_arm_body_lateral": LaunchConfiguration(
                    "response_arm_body_lateral"),
                "response_arm_world_z": LaunchConfiguration(
                    "response_arm_world_z"),
                "response_start": LaunchConfiguration("response_start"),
                "response_duration": LaunchConfiguration("response_duration"),
                "use_sim_time": True,
            }], output="screen",
            on_exit=Shutdown(reason="WBC stability gate finished"))]),
    ])
