from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("go2_piper_bringup")
    nav2_share = get_package_share_directory("nav2_bringup")
    world = os.path.join(share, "worlds", "floor1_navigation.world")
    map_yaml = os.path.join(share, "maps", "floor1.yaml")
    nav_params = os.path.join(share, "config", "nav2_floor1.yaml")
    rviz_config = os.path.join(share, "rviz", "floor1_navigation.rviz")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "simulation.launch.py")),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "world": world,
            "mode": "physics",
            "enable_policy": "true",
            "enable_demo_trot": "true",
            "contact_trot_blend": "1.0",
            "force_assist_enabled": LaunchConfiguration(
                "force_assist_enabled"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
        }.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "params_file": nav_params,
            "use_composition": "False",
            "container_name": "nav2_container",
        }.items())

    detector = Node(
        package="go2_piper_perception", executable="color_detector",
        parameters=[os.path.join(get_package_share_directory("go2_piper_perception"), "config", "perception.yaml"), {
            "use_sim_time": True,
            "rgb_topic": "/d435/camera/image_raw",
            "depth_topic": "/d435/camera/depth/image_raw",
            "info_topic": "/d435/camera/camera_info",
            "min_area": 50,
        }], output="screen")
    mission = Node(
        package="go2_piper_mission", executable="mission_server",
        parameters=[os.path.join(get_package_share_directory("go2_piper_mission"), "config", "mission.yaml"), {
            "use_sim_time": True,
            "physical_grasp": True,
            "assisted_grasp": LaunchConfiguration("assisted_grasp"),
            "virtualize_physical_transport": False,
            "basket_place_enabled": LaunchConfiguration("basket_place_enabled"),
            "friction_transport": LaunchConfiguration("friction_transport"),
            "skip_pick_navigation": True,
            "finish_after_pick": LaunchConfiguration("finish_after_pick"),
            "unlock_base_after_pick": True,
            "reset_cube_on_start": False,
            "detection_timeout": 25.0,
            "pick_stabilize_duration": 1.0,
        }], output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="-4.0"),
        DeclareLaunchArgument("spawn_y", default_value="-2.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("auto_goal", default_value="true"),
        DeclareLaunchArgument("force_assist_enabled", default_value="true"),
        # This integrated entry point starts the mission only after Nav2 has
        # reached the table, so the mission server's captured "start" pose is
        # the table pose rather than the robot's original spawn pose.  Finish
        # after the verified physical lift here; the standalone transport
        # launch retains the full carry-and-return acceptance gate.
        DeclareLaunchArgument("finish_after_pick", default_value="true"),
        DeclareLaunchArgument("assisted_grasp", default_value="true"),
        DeclareLaunchArgument("basket_place_enabled", default_value="true"),
        DeclareLaunchArgument("friction_transport", default_value="true"),
        DeclareLaunchArgument("auto_goal_x", default_value="3.55"),
        DeclareLaunchArgument("auto_goal_y", default_value="2.30"),
        DeclareLaunchArgument("auto_goal_yaw", default_value="0.0"),
        simulation,
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="map_to_odom", arguments=[
                 "--x", "0", "--y", "0", "--z", "0",
                 "--yaw", "0", "--pitch", "0", "--roll", "0",
                 "--frame-id", "map", "--child-frame-id", "odom"]),
        Node(package="nav2_map_server", executable="map_server",
             name="map_server", output="screen",
             parameters=[{"use_sim_time": True, "yaml_filename": map_yaml}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_map", output="screen",
             parameters=[{"use_sim_time": True, "autostart": True,
                          "node_names": ["map_server"]}]),
        navigation,
        TimerAction(period=5.0, actions=[detector]),
        TimerAction(period=15.0, actions=[mission]),
        TimerAction(period=17.0, actions=[Node(
            package="go2_piper_bringup", executable="nav_pick_coordinator",
            parameters=[{"use_sim_time": True,
                         "pickup_zone_center": [3.55, 2.30],
                         "pickup_zone_radius": 0.85,
                         "pickup_camera_yaw_compensation": 0.0,
                         "pickup_staging_distance": 0.0,
                         "auto_start_goal": LaunchConfiguration("auto_goal"),
                         "auto_goal_x": LaunchConfiguration("auto_goal_x"),
                         "auto_goal_y": LaunchConfiguration("auto_goal_y"),
                         "auto_goal_yaw": LaunchConfiguration("auto_goal_yaw"),
                         "auto_goal_delay": 3.0}], output="screen")]),
        TimerAction(period=3.0, actions=[Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", rviz_config], parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")), output="screen")]),
    ])
