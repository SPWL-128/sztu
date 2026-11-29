#!/usr/bin/env python3
"""实验二：由 go2_config 的默认 navigation.yaml 生成三套 Nav2 变体参数。

  config/nav2_rpp_3d.yaml                —— 局部规划器换成 RPP
  config/nav2_mppi_3d.yaml               —— 局部规划器换成 MPPI
  config/nav2_no_global_obstacle_3d.yaml —— global_costmap 去掉实时障碍层

RPP / MPPI 的插件参数从实验一的 config/nav2_{rpp,mppi}.yaml 移植，
速度上限与实验二保持一致（0.3 m/s / 0.5 rad/s）。
用法: python3 scripts/gen_nav2_variants.py
"""
import copy
import os

import yaml

ROOT = '/home/spwl/week3/exp2'
SRC = os.path.join(
    ROOT, 'intelligent_robot/ros2_ws/src/unitree-go2-ros2/robots/configs/'
          'go2_config/config/autonomy/navigation.yaml')
DST = os.path.join(ROOT, 'config')

RPP = {
    'plugin': 'nav2_regulated_pure_pursuit_controller::'
              'RegulatedPurePursuitController',
    'desired_linear_vel': 0.30,
    'lookahead_dist': 0.6,
    'min_lookahead_dist': 0.3,
    'max_lookahead_dist': 0.9,
    'lookahead_time': 1.5,
    'transform_tolerance': 0.3,
    'use_velocity_scaled_lookahead_dist': False,
    'min_approach_linear_velocity': 0.05,
    'approach_velocity_scaling_dist': 0.6,
    'use_collision_detection': True,
    'max_allowed_time_to_collision_up_to_carrot': 1.5,
    'use_regulated_linear_velocity_scaling': True,
    'use_cost_regulated_linear_velocity_scaling': False,
    'regulated_linear_scaling_min_radius': 0.9,
    'regulated_linear_scaling_min_speed': 0.25,
    'use_rotate_to_heading': True,
    'allow_reversing': False,
    'rotate_to_heading_min_angle': 0.785,
    'max_angular_accel': 1.5,
    'max_robot_pose_search_dist': 10.0,
}

MPPI = {
    'plugin': 'nav2_mppi_controller::MPPIController',
    'time_steps': 56,
    'model_dt': 0.05,
    'batch_size': 1000,
    'vx_std': 0.2,
    'vy_std': 0.1,
    'wz_std': 0.3,
    'vx_max': 0.30,
    'vx_min': -0.10,
    'vy_max': 0.0,
    'wz_max': 0.5,
    'iteration_count': 1,
    'prune_distance': 1.7,
    'transform_tolerance': 0.3,
    'temperature': 0.3,
    'gamma': 0.015,
    'motion_model': 'DiffDrive',
    'visualize': False,
    'TrajectoryVisualizer': {'trajectory_step': 5, 'time_step': 3},
    'AckermannConstraints': {'min_turning_r': 0.2},
    'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic',
                'GoalAngleCritic', 'PathAlignCritic', 'PathFollowCritic',
                'PathAngleCritic', 'PreferForwardCritic'],
    'ConstraintCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 4.0},
    'GoalCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                   'threshold_to_consider': 1.4},
    'GoalAngleCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 3.0,
                        'threshold_to_consider': 0.5},
    'PreferForwardCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                            'threshold_to_consider': 0.5},
    'CostCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 3.81,
                   'critical_cost': 300.0, 'consider_footprint': True,
                   'collision_cost': 1000000.0, 'near_goal_distance': 1.0},
    'PathAlignCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 14.0,
                        'max_path_occupancy_ratio': 0.05,
                        'trajectory_point_step': 4,
                        'threshold_to_consider': 0.5,
                        'offset_from_furthest': 20,
                        'use_path_orientations': False},
    'PathFollowCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                         'offset_from_furthest': 5,
                         'threshold_to_consider': 1.4},
    'PathAngleCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                        'offset_from_furthest': 4,
                        'threshold_to_consider': 0.5,
                        'max_angle_to_furthest': 1.0, 'mode': 0},
}


def dump(data, path):
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False,
                       allow_unicode=True)
    print('wrote', path)


def main():
    with open(SRC) as f:
        base = yaml.safe_load(f)

    rpp = copy.deepcopy(base)
    rpp['controller_server']['ros__parameters']['FollowPath'] = RPP
    dump(rpp, os.path.join(DST, 'nav2_rpp_3d.yaml'))

    mppi = copy.deepcopy(base)
    mppi['controller_server']['ros__parameters']['FollowPath'] = MPPI
    dump(mppi, os.path.join(DST, 'nav2_mppi_3d.yaml'))

    noobs = copy.deepcopy(base)
    gc = noobs['global_costmap']['global_costmap']['ros__parameters']
    gc['plugins'] = ['static_layer', 'inflation_layer']
    gc.pop('obstacle_layer', None)
    dump(noobs, os.path.join(DST, 'nav2_no_global_obstacle_3d.yaml'))


if __name__ == '__main__':
    main()
