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
    default_world = os.path.join(share, "worlds", "floor1_navigation_course_obstacles.world")
    default_fast_lio_config = os.path.join(share, "config", "fastlio_localization.yaml")
    default_open3d_config = os.path.join(share, "config", "open3d_loc_sim.yaml")
    default_map_yaml = os.path.join(get_package_share_directory("go2_piper_bringup"), "maps", "go2_course1_map.yaml")
    mission_cfg = os.path.join(get_package_share_directory("go2_piper_mission"), "config", "mission.yaml")
    perception_cfg = os.path.join(get_package_share_directory("go2_piper_perception"), "config", "perception.yaml")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "simulation.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"), "mode": LaunchConfiguration("mode"),
            "world": LaunchConfiguration("world"), "enable_policy": LaunchConfiguration("enable_policy"),
            "trace_path": LaunchConfiguration("trace_path"),
            "trace_max_samples": LaunchConfiguration("trace_max_samples"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
            "publish_odom_tf": "false",
        }.items(),
    )
    fast_lio = Node(package="fast_lio", executable="fastlio_mapping", name="laserMapping", output="screen",
                    parameters=[LaunchConfiguration("fast_lio_config"), {"use_sim_time": LaunchConfiguration("use_sim_time")}])
    open3d = Node(package="open3d_loc", executable="global_localization_node", name="open3d_global_localization",
                  output="screen", parameters=[LaunchConfiguration("open3d_config"), {
                      "map_path": LaunchConfiguration("map_path"), "use_sim_time": LaunchConfiguration("use_sim_time")}])
    camera_init2odom = Node(package="tf2_ros", executable="static_transform_publisher", name="camera_init2odom",
                            output="screen", arguments=["0", "0", "0", "0", "0", "0", "1", "camera_init", "odom"])
    map_to_base = Node(package="tf2_ros", executable="static_transform_publisher", name="body2base", output="screen",
                       arguments=["--x", "-0.0835", "--y", "-0.02329", "--z", "-0.2499",
                                  "--yaw", "0", "--pitch", "-0.785398", "--roll", "0",
                                  "--frame-id", "body", "--child-frame-id", "base"])
    odom_relay = Node(package="go2_piper_bringup", executable="odom_relay", name="open3d_odom_relay", output="screen",
                      condition=IfCondition(LaunchConfiguration("relay_odom")),
                      parameters=[{"input_topic": LaunchConfiguration("odom_topic"), "output_topic": "/odom",
                                   "use_sim_time": LaunchConfiguration("use_sim_time"), "enabled": LaunchConfiguration("relay_odom")}])
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(go2_piper_navigation_config_share, "launch", "nav2_fastlio.launch.py")),
        launch_arguments={"use_sim_time": LaunchConfiguration("use_sim_time"), "map": LaunchConfiguration("map_yaml"),
                          "params_file": LaunchConfiguration("nav2_params"), "cloud_topic": LaunchConfiguration("scan_input_topic"),
                          "rviz": LaunchConfiguration("rviz")}.items(),
    )
    goal_gateway = Node(package="go2_piper_bringup", executable="course1_goal_gateway", name="course1_goal_gateway",
                        output="screen", parameters=[{"input_goal_topic": "/move_base_simple/goal", "navigation_goal_topic": "/go2_piper/nav_goal",
                            "capture_min_x": 0.05, "capture_max_x": 1.10, "capture_min_y": -0.55, "capture_max_y": 0.45,
                            "mission_color": "green", "mission_rearm_delay": 2.5,
                            "use_mission": False}])
    nav_pick_coordinator = Node(
        package="go2_piper_bringup", executable="nav_pick_coordinator",
        name="go2_piper_nav_pick_coordinator", output="screen",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # The PCD map is expressed relative to the mapping start at
            # Gazebo (-4,-2), not in Gazebo world coordinates.  The calibrated
            # table staging pose (3.55,2.30) is therefore (7.55,4.30) in map.
            "pickup_zone_center": [7.55, 4.30],
            "pickup_zone_radius": 1.00,
            # Preserve the original demo's fixed navigation staging offset:
            # waypoint (1.40, 0.20) for cube (1.98, 0.20), i.e. 0.58 m behind
            # the cube.  For this world's cube (4.45, 2.30), the staging pose
            # is odom (3.87, 2.30), or map (7.87, 4.30).  Visual servoing then
            # advances to the measured grasp stance near map (8.015, 4.287).
            # Keep the validated table-front position, with map yaw corrected
            # so the body arrives facing the table in the Gazebo/world frame.
            "pickup_fixed_pose": [7.87, 4.30, -0.247],
            "target_color": "green",
            "pickup_camera_yaw_compensation": 0.0,
            "pickup_staging_distance": 0.0,
            "auto_start_goal": False,
        }])
    twist_mux = Node(package="twist_mux", executable="twist_mux", name="twist_mux", output="screen",
                     parameters=[os.path.join(get_package_share_directory("go2_piper_navigation_config"), "config", "autonomy", "twist_mux.yaml")],
                     remappings=[("cmd_vel_out", "/cmd_vel")])
    teleop_gui = Node(package="go2_piper_bringup", executable="teleop_gui", name="navigation_teleop_gui", condition=IfCondition(LaunchConfiguration("enable_teleop")), output="screen",
                      parameters=[{"enable_arm": True}])
    detector = Node(package="go2_piper_perception", executable="color_detector", name="color_detector", output="screen",
                    parameters=[perception_cfg, {"use_sim_time": LaunchConfiguration("use_sim_time"),
                        "rgb_topic": "/d435/camera/image_raw", "depth_topic": "/d435/camera/depth/image_raw",
                        "info_topic": "/d435/camera/camera_info", "min_area": 50}],
                    condition=IfCondition(LaunchConfiguration("enable_mission_perception")))
    mission_server = Node(package="go2_piper_mission", executable="mission_server", name="mission_server", output="screen",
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
                              # Preserve the validated demo visual-servo behavior,
                              # but express its target in this world's odom frame.
                              # Nav2 map (8.015, 4.287, 0.021) resolves to
                              # odom (4.015, 2.287, 0.021), 0.435 m from the cube.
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
                              # Mission fine alignment runs in odom/Gazebo,
                              # unlike the Nav2 staging goal above (map).
                          }],
                          condition=IfCondition(LaunchConfiguration("enable_mission_server")))

    return LaunchDescription([
        DeclareLaunchArgument("enable_teleop", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"), DeclareLaunchArgument("mode", default_value="physics"),
        DeclareLaunchArgument("world", default_value=default_world), DeclareLaunchArgument("enable_policy", default_value="true"),
        DeclareLaunchArgument("trace_path", default_value=""), DeclareLaunchArgument("trace_max_samples", default_value="1000"),
        DeclareLaunchArgument("spawn_x", default_value="-4.0"), DeclareLaunchArgument("spawn_y", default_value="-2.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("freeze_arm_mode", default_value="startup"),
        DeclareLaunchArgument("use_sim_time", default_value="true"), DeclareLaunchArgument("map_path", default_value=os.path.join(get_package_share_directory("go2_piper_bringup"), "maps", "go2_course1_map.pcd")),
        DeclareLaunchArgument("map_yaml", default_value=default_map_yaml),
        DeclareLaunchArgument("fast_lio_config", default_value=default_fast_lio_config), DeclareLaunchArgument("open3d_config", default_value=default_open3d_config),
        DeclareLaunchArgument("nav2_params", default_value=os.path.join(go2_piper_navigation_config_share, "config/autonomy/navigation.yaml")),
        DeclareLaunchArgument("relay_odom", default_value="false"), DeclareLaunchArgument("scan_input_topic", default_value="/cloud_registered"),
        DeclareLaunchArgument("odom_topic", default_value="/Odometry"), DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("enable_table_capture", default_value="true"), DeclareLaunchArgument("enable_mission_server", default_value="true"),
        DeclareLaunchArgument("enable_mission_perception", default_value="true"),
        mission_server, simulation, fast_lio, open3d, camera_init2odom, map_to_base, odom_relay, twist_mux, nav2,
        goal_gateway, nav_pick_coordinator, detector,
        teleop_gui,
    ])
