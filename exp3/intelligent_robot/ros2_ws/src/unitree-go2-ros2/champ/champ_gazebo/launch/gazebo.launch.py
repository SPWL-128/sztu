import os

import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers.on_process_exit import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression


def _is_true(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def _start_gazebo_server(context, *, gazebo_world, gazebo_config, launch_dir,
                         safe_controller_startup):
    """Start paused in safe mode so gravity cannot outrun controller startup."""
    cmd = ["gzserver"]
    if _is_true(safe_controller_startup.perform(context)):
        cmd.append("-u")

    cmd.extend([
        "-s",
        "libgazebo_ros_init.so",
        "-s",
        "libgazebo_ros_factory.so",
        gazebo_world.perform(context),
        "--ros-args",
        "--params-file",
        gazebo_config,
    ])

    return [ExecuteProcess(cmd=cmd, cwd=[launch_dir], output="screen")]


def _after_controllers_exit(event, context, *, safe_controller_startup,
                            keep_paused):
    """Unpause only after the controller spawner reports success."""
    if event.returncode != 0:
        return [LogInfo(msg=(
            "ERROR: Controller startup failed; Gazebo remains paused to prevent the "
            "robot from collapsing."
        ))]

    if not _is_true(safe_controller_startup.perform(context)):
        return [LogInfo(msg="Controllers are active (legacy unpaused startup mode).")]

    if _is_true(keep_paused.perform(context)):
        return [LogInfo(msg="Controllers are active; Gazebo remains paused by request.")]

    return [
        LogInfo(msg="Controllers are active; unpausing Gazebo physics."),
        ExecuteProcess(
            cmd=[
                "ros2", "service", "call", "/unpause_physics",
                "std_srvs/srv/Empty", "{}",
            ],
            output="screen",
        ),
    ]


def _start_controller_sequence(event, context, *, safe_controller_startup,
                               controller_start_delay, safe_loader,
                               legacy_spawner):
    """Select the safe or legacy path after the model spawn has completed."""
    if event.returncode != 0:
        return [LogInfo(msg=(
            "ERROR: Robot spawning failed; controller startup was not attempted."
        ))]

    controller_action = (
        safe_loader
        if _is_true(safe_controller_startup.perform(context))
        else legacy_spawner
    )
    return [TimerAction(
        period=max(0.0, float(controller_start_delay.perform(context))),
        actions=[controller_action],
    )]


def _after_safe_loader_exit(event, context, *, startup_supervisor):
    """Start the bounded activation supervisor after configuration succeeds."""
    if event.returncode != 0:
        return [LogInfo(msg=(
            "ERROR: Controller loading/configuration failed; Gazebo remains "
            "paused to prevent the robot from collapsing."
        ))]

    return [
        LogInfo(msg=(
            "Controllers are configured; safely activating them while Gazebo "
            "remains paused."
        )),
        startup_supervisor,
    ]


def _after_safe_supervisor_exit(event, context):
    if event.returncode != 0:
        return [LogInfo(msg=(
            "ERROR: Safe controller startup failed; Gazebo remains paused."
        ))]
    return [LogInfo(msg="Safe controller startup completed successfully.")]


def generate_launch_description():

    robot_name = LaunchConfiguration("robot_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")
    headless = LaunchConfiguration("headless")
    paused = LaunchConfiguration("paused")
    safe_controller_startup = LaunchConfiguration("safe_controller_startup")
    controller_start_delay = LaunchConfiguration("controller_start_delay")
    controller_manager_timeout = LaunchConfiguration("controller_manager_timeout")
    lite = LaunchConfiguration("lite")
    ros_control_file = LaunchConfiguration("ros_control_file")
    world_init_x = LaunchConfiguration("world_init_x")
    world_init_y = LaunchConfiguration("world_init_y")
    world_init_z = LaunchConfiguration("world_init_z")
    world_init_heading = LaunchConfiguration("world_init_heading")
    gazebo_world = LaunchConfiguration("world")
    gz_pkg_share = launch_ros.substitutions.FindPackageShare(package="champ_gazebo").find(
        "champ_gazebo"
    )

    declare_robot_name = DeclareLaunchArgument("robot_name", default_value="champ")
    declare_use_sim_time = DeclareLaunchArgument("use_sim_time", default_value="True")
    declare_gui = DeclareLaunchArgument("gui", default_value="True")
    declare_headless = DeclareLaunchArgument("headless", default_value="False")
    declare_paused = DeclareLaunchArgument(
        "paused", default_value="False",
        description="Keep Gazebo paused after controllers become active",
    )
    declare_safe_controller_startup = DeclareLaunchArgument(
        "safe_controller_startup", default_value="True",
        description=(
            "Start physics paused and unpause only after all controllers are active"
        ),
    )
    declare_controller_start_delay = DeclareLaunchArgument(
        "controller_start_delay", default_value="0.0",
        description=(
            "Diagnostic wall-time delay before controller startup; use with "
            "safe_controller_startup false/true for an A/B startup-race test"
        ),
    )
    declare_controller_manager_timeout = DeclareLaunchArgument(
        "controller_manager_timeout", default_value="60.0",
        description="Seconds the controller spawner waits for manager/services",
    )
    declare_lite = DeclareLaunchArgument("lite", default_value="False")
    declare_ros_control_file = DeclareLaunchArgument(
        "ros_control_file",
        default_value=os.path.join(gz_pkg_share, "config/ros_control.yaml"),
    )
    declare_gazebo_world = DeclareLaunchArgument(
        "world", default_value=os.path.join(gz_pkg_share, "worlds/default.world")
    )
    declare_world_init_x = DeclareLaunchArgument("world_init_x", default_value="0.0")
    declare_world_init_y = DeclareLaunchArgument("world_init_y", default_value="0.0")
    declare_world_init_z = DeclareLaunchArgument("world_init_z", default_value="0.6")
    declare_world_init_heading = DeclareLaunchArgument(
        "world_init_heading", default_value="0.6"
    )

    pkg_share = launch_ros.substitutions.FindPackageShare(package="champ_description").find("champ_description")
    default_model_path = os.path.join(pkg_share, "urdf/champ.urdf.xacro")

    declare_description_path = DeclareLaunchArgument(name="description_path", default_value=default_model_path, description="Absolute path to robot urdf file")

    config_pkg_share = launch_ros.substitutions.FindPackageShare(
        package="champ_config"
    ).find("champ_config")
    
    links_config = os.path.join(config_pkg_share, "config/links/links.yaml")
    gazebo_config = os.path.join(launch_ros.substitutions.FindPackageShare(
        package="champ_gazebo"
    ).find("champ_gazebo"), "config/gazebo.yaml")
    launch_dir = os.path.join(pkg_share, "launch")
    # Specify the actions
    start_gazebo_server_cmd = OpaqueFunction(
        function=_start_gazebo_server,
        kwargs={
            "gazebo_world": gazebo_world,
            "gazebo_config": gazebo_config,
            "launch_dir": launch_dir,
            "safe_controller_startup": safe_controller_startup,
        },
    )


    start_gazebo_client_cmd = ExecuteProcess(
        # Compare case-insensitively because nested launch defaults may be
        # rendered as "True"/"False" rather than lowercase strings.
        condition=IfCondition(PythonExpression([
            "'", gui, "'.lower() == 'true' and '",
            headless, "'.lower() == 'false'",
        ])),
        cmd=["gzclient"],
        cwd=[launch_dir],
        output="screen",
    )
    start_gazebo_spawner_cmd = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-entity",
            robot_name,
            "-topic",
            "/robot_description",
            "-robot_namespace",
            "",
            "-x",
            world_init_x,
            "-y",
            world_init_y,
            "-z",
            world_init_z,
            "-R",
            "0",
            "-P",
            "0",
            "-Y",
            world_init_heading,
        ],
    )

    # TODO as for right now, running contact sensor results in RTF being reduced by factor of 2x.
    # So it needs to be fixed before using that. Unsure what it does actually because even without it
    # Champ seems to be all right
    contact_sensor = Node(
        package="champ_gazebo",
        executable="contact_sensor",
        output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")},links_config],
        # prefix=['xterm -e gdb -ex run --args'],
    )

    robot_description = {"robot_description": Command(["xacro '", LaunchConfiguration("description_path"), "'"])}


    legacy_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="go2_legacy_controller_spawner",
        output="screen",
        arguments=[
            "joint_states_controller",
            "joint_group_effort_controller",
            "--controller-manager-timeout", controller_manager_timeout,
            "--service-call-timeout", controller_manager_timeout,
            "--switch-timeout", controller_manager_timeout,
            "--activate-as-group",
        ],
    )

    safe_controller_loader = Node(
        package="controller_manager",
        executable="spawner",
        name="go2_controller_loader",
        output="screen",
        arguments=[
            "joint_states_controller",
            "joint_group_effort_controller",
            "--controller-manager-timeout", controller_manager_timeout,
            "--service-call-timeout", controller_manager_timeout,
            "--switch-timeout", controller_manager_timeout,
            "--inactive",
        ],
    )

    startup_supervisor = Node(
        package="champ_gazebo",
        executable="safe_controller_startup.py",
        name="go2_safe_controller_startup",
        output="screen",
        arguments=[
            "--controllers",
            "joint_states_controller",
            "joint_group_effort_controller",
            "--timeout", controller_manager_timeout,
            "--keep-paused", paused,
        ],
    )

    # Wait for the robot to exist, then use the retrying controller_manager
    # spawner. The optional delay is a deterministic low-performance fault
    # injection used by the startup regression test.
    load_controllers_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=start_gazebo_spawner_cmd,
            on_exit=lambda event, context: _start_controller_sequence(
                event,
                context,
                safe_controller_startup=safe_controller_startup,
                controller_start_delay=controller_start_delay,
                safe_loader=safe_controller_loader,
                legacy_spawner=legacy_controller_spawner,
            ),
        )
    )

    activate_after_safe_load = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=safe_controller_loader,
            on_exit=lambda event, context: _after_safe_loader_exit(
                event,
                context,
                startup_supervisor=startup_supervisor,
            ),
        )
    )

    finish_safe_controller_startup = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=startup_supervisor,
            on_exit=_after_safe_supervisor_exit,
        )
    )

    finish_legacy_controller_startup = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=legacy_controller_spawner,
            on_exit=lambda event, context: _after_controllers_exit(
                event,
                context,
                safe_controller_startup=safe_controller_startup,
                keep_paused=paused,
            ),
        )
    )

    return LaunchDescription(
        [
            declare_robot_name,
            declare_use_sim_time,
            declare_gui,
            declare_headless,
            declare_paused,
            declare_safe_controller_startup,
            declare_controller_start_delay,
            declare_controller_manager_timeout,
            declare_lite,
            declare_ros_control_file,
            declare_gazebo_world,
            declare_world_init_x,
            declare_world_init_y,
            declare_world_init_z,
            declare_world_init_heading,
            declare_description_path,
            start_gazebo_server_cmd,
            start_gazebo_client_cmd,
            start_gazebo_spawner_cmd,
            load_controllers_after_spawn,
            activate_after_safe_load,
            finish_safe_controller_startup,
            finish_legacy_controller_startup,
            # contact_sensor  # Disabled: eats 200% CPU, halves RTF, not needed for locomotion
        ]
    )
