from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    go2_piper_navigation_config_share = get_package_share_directory("go2_piper_navigation_config")
    default_map_yaml = os.path.join(get_package_share_directory("go2_piper_bringup"), "maps", "go2_course1_map.yaml")
    mission_cfg = os.path.join(
        get_package_share_directory("go2_piper_mission"),
        "config", "mission.yaml")
    perception_cfg = os.path.join(
        get_package_share_directory("go2_piper_perception"),
        "config", "perception.yaml")

    mission_server = Node(
        package="go2_piper_mission", executable="mission_server",
        name="mission_server", output="screen",
        parameters=[mission_cfg, {
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "physical_grasp": True,
            "physical_target_from_gazebo": True,
            "assisted_grasp": True,
            "virtualize_physical_transport": False,
            "skip_pick_navigation": True,
            "finish_after_pick": True,
            "unlock_base_after_pick": True,
            "reset_cube_on_start": False,
            "detection_timeout": 25.0,
            "pre_detection_coarse_align_enabled": True,
            "pre_detection_target_xy": [4.45, 2.30],
            "pre_detection_standoff": 0.44,
            "visual_search_enabled": False,
            "visual_search_initial_wait": 0.25,
            "align_body_to_target": True,
            "grasp_standoff": 0.44,
            "coarse_alignment_threshold": 0.30,
            "coarse_alignment_gain": 0.85,
            "alignment_max_heading_error": 1.30,
            "pick_stabilize_duration": 1.0,
        }],
        condition=IfCondition(LaunchConfiguration("enable_mission_server")),
    )
    twist_mux = Node(
        package="twist_mux", executable="twist_mux", name="twist_mux",
        output="screen",
        parameters=[os.path.join(
            go2_piper_navigation_config_share, "config", "autonomy", "twist_mux.yaml")],
        remappings=[("cmd_vel_out", "/cmd_vel")],
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            go2_piper_navigation_config_share, "launch", "nav2_fastlio.launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "map": LaunchConfiguration("map_yaml"),
            "params_file": LaunchConfiguration("nav2_params"),
            "cloud_topic": LaunchConfiguration("scan_input_topic"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )
    goal_gateway = Node(
        package="go2_piper_bringup", executable="course1_goal_gateway",
        name="course1_goal_gateway", output="screen",
        parameters=[{
            "input_goal_topic": "/move_base_simple/goal",
            "navigation_goal_topic": "/go2_piper/nav_goal",
            "capture_min_x": 0.05,
            "capture_max_x": 1.10,
            "capture_min_y": -0.55,
            "capture_max_y": 0.45,
            "mission_color": "green",
            "mission_rearm_delay": 2.5,
            "use_mission": False,
        }],
    )
    nav_pick_coordinator = Node(
        package="go2_piper_bringup", executable="nav_pick_coordinator",
        name="go2_piper_nav_pick_coordinator", output="screen",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "pickup_zone_center": [7.55, 4.30],
            "pickup_zone_radius": 1.00,
            "pickup_fixed_pose": [7.87, 4.30, -0.247],
            "target_color": "green",
            "pickup_camera_yaw_compensation": 0.0,
            "pickup_staging_distance": 0.0,
            "auto_start_goal": False,
        }],
    )
    detector = Node(
        package="go2_piper_perception", executable="color_detector",
        name="color_detector", output="screen",
        parameters=[perception_cfg, {
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "rgb_topic": "/d435/camera/image_raw",
            "depth_topic": "/d435/camera/depth/image_raw",
            "info_topic": "/d435/camera/camera_info",
            "min_area": 50,
        }],
        condition=IfCondition(
            LaunchConfiguration("enable_mission_perception")),
    )
    teleop_gui = Node(
        package="go2_piper_bringup", executable="teleop_gui",
        name="navigation_teleop_gui", condition=IfCondition(LaunchConfiguration("enable_teleop")), output="screen",
        parameters=[{"enable_arm": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("enable_teleop", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("map_yaml", default_value=default_map_yaml),
        DeclareLaunchArgument(
            "nav2_params",
            default_value=os.path.join(
                go2_piper_navigation_config_share, "config/autonomy/navigation.yaml")),
        DeclareLaunchArgument(
            "scan_input_topic", default_value="/cloud_registered"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("enable_table_capture", default_value="true"),
        DeclareLaunchArgument("enable_mission_server", default_value="true"),
        DeclareLaunchArgument(
            "enable_mission_perception", default_value="true"),
        mission_server,
        twist_mux,
        nav2,
        goal_gateway,
        nav_pick_coordinator,
        detector,
        teleop_gui,
    ])
