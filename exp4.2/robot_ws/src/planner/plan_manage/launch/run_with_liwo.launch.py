import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # --- 参数定义 ---
    map_size_x = LaunchConfiguration('map_size_x', default=50.0)
    map_size_y = LaunchConfiguration('map_size_y', default=50.0)
    map_size_z = LaunchConfiguration('map_size_z', default=8.0)

    # 本工程 FAST-LIO + Open3D + navigation_coordinator 默认输入，禁止默认回退到真值。
    # X-FAST_LIWO: odom_topic=x_fast_liwo/lio_odom cloud_topic=x_fast_liwo/world_cloud frame_id=map
    odom_topic = LaunchConfiguration('odom_topic', default='/navigation/odometry')
    cloud_topic = LaunchConfiguration('cloud_topic', default='/cloud_registered')
    frame_id = LaunchConfiguration('frame_id', default='camera_init')

    max_vel = LaunchConfiguration('max_vel', default=0.4)
    max_acc = LaunchConfiguration('max_acc', default=0.8)
    planning_horizon = LaunchConfiguration('planning_horizon', default=1.5)
    flight_type = LaunchConfiguration('flight_type')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    # --- 声明参数 ---
    map_size_x_cmd = DeclareLaunchArgument('map_size_x', default_value=map_size_x)
    map_size_y_cmd = DeclareLaunchArgument('map_size_y', default_value=map_size_y)
    map_size_z_cmd = DeclareLaunchArgument('map_size_z', default_value=map_size_z)
    odom_topic_cmd = DeclareLaunchArgument('odom_topic', default_value=odom_topic)
    cloud_topic_cmd = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic)
    frame_id_cmd = DeclareLaunchArgument('frame_id', default_value=frame_id)
    max_vel_cmd = DeclareLaunchArgument('max_vel', default_value=max_vel)
    max_acc_cmd = DeclareLaunchArgument('max_acc', default_value=max_acc)
    planning_horizon_cmd = DeclareLaunchArgument('planning_horizon', default_value=planning_horizon)

    # --- ego_planner 节点（无 drone_0_ 前缀，直接对接 X-FAST_LIWO） ---
    ego_planner_node = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='ego_planner_node',
        output='screen',
        remappings=[
            ('odom_world', odom_topic),
            ('/move_base_simple/goal', '/goal_pose'),
            ('planning/bspline', 'planning/bspline'),
            ('planning/data_display', 'planning/data_display'),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline'),
            ('grid_map/odom', odom_topic),
            ('grid_map/cloud', cloud_topic),
            ('grid_map/occupancy_inflate', 'grid_map/occupancy_inflate'),
        ],
        parameters=[
            LaunchConfiguration('geometry_config'),
            {'use_sim_time': sim},
            # FSM
            {'fsm/flight_type': ParameterValue(flight_type, value_type=int)},
            {'fsm/reference_path_topic': LaunchConfiguration('path_topic')},
            {'fsm/require_localization': False},
            {'local_frame': frame_id},
            {'ground/planning_horizon': planning_horizon},
            {'reference/waypoint_spacing': 0.6},
            {'fsm/thresh_replan_time': 1.0},
            {'fsm/thresh_no_replan_meter': 1.0},
            {'fsm/planning_horizon': planning_horizon},
            {'fsm/planning_horizen_time': 3.0},
            {'fsm/emergency_time': 1.0},
            {'fsm/realworld_experiment': False},
            {'fsm/fail_safe': True},
            # 航点（flight_type=1 时由 RViz2 手动指定，这里仅占位）
            {'fsm/waypoint_num': 1},
            {'fsm/waypoint0_x': 0.0},
            {'fsm/waypoint0_y': 0.0},
            {'fsm/waypoint0_z': 1.0},
            # Grid map
            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': map_size_x},
            {'grid_map/map_size_y': map_size_y},
            {'grid_map/map_size_z': map_size_z},
            {'grid_map/local_update_range_x': 5.5},
            {'grid_map/local_update_range_y': 5.5},
            {'grid_map/local_update_range_z': 4.5},
            # Live point-cloud occupancy inflation. Full-body terrain
            # traversability is owned by the global planner.
            {'grid_map/obstacles_inflation': 0.12},
            {'grid_map/cylindrical_inflation': True},
            {'grid_map/local_map_margin': 10},
            {'grid_map/ground_height': -2.0},
            # 使用点云输入（非深度相机）
            {'grid_map/use_depth_filter': True},
            {'grid_map/depth_filter_tolerance': 0.15},
            {'grid_map/depth_filter_maxdist': 5.0},
            {'grid_map/depth_filter_mindist': 0.2},
            {'grid_map/depth_filter_margin': 2},
            {'grid_map/k_depth_scaling_factor': 1000.0},
            {'grid_map/skip_pixel': 2},
            # 概率更新
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},
            {'grid_map/min_ray_length': 0.1},
            {'grid_map/max_ray_length': 4.5},
            {'grid_map/virtual_ceil_height': -10.0},
            {'grid_map/visualization_truncate_height': 8.0},
            {'grid_map/show_occ_time': False},
            {'grid_map/pose_type': 1},
            {'grid_map/frame_id': frame_id},
            # Planner manager
            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/max_jerk': 4.0},
            {'manager/control_points_distance': 0.15},
            {'manager/feasibility_tolerance': 0.05},
            {'manager/planning_horizon': planning_horizon},
            {'manager/use_distinctive_trajs': False},
            {'manager/drone_id': 0},
            # 轨迹优化
            {'optimization/lambda_smooth': 1.0},
            {'optimization/lambda_collision': 0.5},
            {'optimization/lambda_feasibility': 0.1},
            {'optimization/lambda_fitness': 1.0},
            {'optimization/lambda_ground_path': 20.0},
            {'optimization/dist0': 0.15},
            {'optimization/swarm_clearance': 0.5},
            {'optimization/max_vel': max_vel},
            {'optimization/max_acc': max_acc},
            # B-spline
            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
            {'bspline/limit_ratio': 1.1},
            # 预测
            {'prediction/obj_num': 0},
            {'prediction/lambda': 1.0},
            {'prediction/predict_rate': 1.0},
        ]
    )

    # --- traj_server 节点 ---
    traj_server_node = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',
        remappings=[
            ('/position_cmd', 'planning/pos_cmd'),
            ('planning/bspline', 'planning/bspline'),
        ],
        parameters=[
            {'traj_server/time_forward': 1.0, 'use_sim_time': sim, 'frame_id': frame_id,
             'require_valid_signal': ParameterValue(PythonExpression([flight_type, ' == 3']), value_type=bool)}
        ]
    )

    # --- waypoint_generator 节点 ---
    waypoint_generator_node = Node(
        package='waypoint_generator',
        executable='waypoint_generator',
        name='waypoint_generator',
        condition=IfCondition(PythonExpression([flight_type, ' == 1'])),
        output='screen',
        remappings=[
            ('odom', odom_topic),
            ('goal', '/goal_pose'),
            ('traj_start_trigger', '/traj_start_trigger'),
        ],
        parameters=[
            {'waypoint_type': 'manual-lonely-waypoint', 'use_sim_time': sim}
        ]
    )

    # --- RViz2 ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(
            get_package_share_directory('ego_planner'), 'launch', 'liwo.rviz'), '-f', frame_id],
        remappings=[('/cloud_registered', cloud_topic), ('/navigation/odometry', odom_topic),
                    ('/planned_path', LaunchConfiguration('path_topic'))],
        output='screen',
        parameters=[{'use_sim_time': sim}],
    )

    # --- 组装 ---
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('flight_type', default_value='3', description='3 external global Path; 1 manual goal'))
    ld.add_action(DeclareLaunchArgument('path_topic', default_value='/navigation/global_path_local',
                                      description='Path in odom frame; map-frame LIWO can use /planned_path or /pct_path'))
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('rviz', default_value='true'))
    ld.add_action(DeclareLaunchArgument('geometry_config', default_value=os.path.join(
        get_package_share_directory('jie_octomap'), 'config', 'quadruped.yaml')))
    ld.add_action(map_size_x_cmd)
    ld.add_action(map_size_y_cmd)
    ld.add_action(map_size_z_cmd)
    ld.add_action(odom_topic_cmd)
    ld.add_action(cloud_topic_cmd)
    ld.add_action(frame_id_cmd)
    ld.add_action(max_vel_cmd)
    ld.add_action(max_acc_cmd)
    ld.add_action(planning_horizon_cmd)

    ld.add_action(ego_planner_node)
    ld.add_action(traj_server_node)
    ld.add_action(waypoint_generator_node)
    ld.add_action(rviz_node)

    return ld
