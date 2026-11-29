#!/usr/bin/env python3
"""Original jie GUI integration, using a virtual display and an isolated Domain.

Tests real PCD conversion, voxel coverage, both floors, mouse picking, manual
planning, localized goal routing, cancellation and saving. No Gazebo / RL runs.
"""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import vtk
from PyQt5.QtWidgets import QApplication
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from jie_octomap.pcd_map_import_gui import PcdMapImportWindow
from test_octomap import make_scene


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map-path', type=Path)
    parser.add_argument('--start', nargs=3, type=float, default=[.4, 0., .35])
    parser.add_argument('--goal', nargs=3, type=float, default=[7.4, 0., 1.55])
    args = parser.parse_args()
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) != 0, 'Use an unused nonzero Domain'
    tmp = Path(tempfile.mkdtemp(prefix='unitree_jie_gui_'))
    pcd = args.map_path.resolve() if args.map_path else tmp / 'stairs.pcd'
    if not args.map_path: make_scene(pcd)
    rclpy.init()
    app = QApplication([])
    n = Node('jie_gui_integration_test')
    w = PcdMapImportWindow()
    w.show()
    processes, logs = [], []
    state = {'path': None, 'local': None, 'nav_goals': [], 'starts': [], 'reachable': None}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(NavPath, '/planned_path', lambda m: state.update(path=m), latched)
    n.create_subscription(NavPath, '/navigation/global_path_local', lambda m: state.update(local=m), latched)
    n.create_subscription(PoseStamped, '/navigation/goal', lambda m: state['nav_goals'].append(m), 10)
    n.create_subscription(PointStamped, '/start_point', lambda m: state['starts'].append(m), 10)
    n.create_subscription(
        Marker, '/reachable_traversable_cells_markers', lambda m: state.update(reachable=m), latched)
    pubs = {topic: n.create_publisher(Odometry, topic, 10) for topic in
            ['/baselink2map', '/navigation/odometry', '/odom2map']}
    ready_pub = n.create_publisher(Bool, '/localization_ready', 10)
    ready = True
    origin = tuple(args.start)

    def start(args, name):
        log = (tmp / name).open('w')
        logs.append(log)
        processes.append(subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True))

    def step():
        for topic, pub in pubs.items():
            m = Odometry()
            m.header.stamp = n.get_clock().now().to_msg()
            m.header.frame_id = 'camera_init' if topic == '/navigation/odometry' else 'map'
            m.child_frame_id = 'camera_init' if topic == '/odom2map' else 'nav_base'
            m.pose.pose.orientation.w = 1.0
            if topic != '/odom2map':
                m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = origin
            pub.publish(m)
        ready_pub.publish(Bool(data=ready))
        app.processEvents()
        for _ in range(6):
            rclpy.spin_once(n, timeout_sec=0.001)
        time.sleep(.01)
        assert all(p.poll() is None for p in processes), f'Child exited; see {tmp}'

    def wait_for(predicate, seconds=90):
        end = time.monotonic() + seconds
        while not predicate() and time.monotonic() < end:
            step()
        assert predicate(), f'Timeout: {w.status_label.text()}; {tmp}'

    try:
        start(['ros2', 'launch', 'jie_octomap', 'import_pcd_map.launch.py',
               'gui:=false', 'publish_traversable:=true', 'use_sim_time:=false'], 'jie.log')
        start(['ros2', 'run', 'jie_octomap', 'map_package_manager'], 'save.log')
        coordinator_args = [
            'ros2', 'run', 'quadruped_navigation', 'navigation_coordinator.py',
            '--ros-args', '-p', 'publish_cmd_vel:=false',
        ]
        if args.map_path:
            # This fixture drives synthetic localization from the GUI event
            # loop. Rendering the 100k-cell real map briefly pauses that loop;
            # production localization and the coordinator are separate
            # processes and retain the normal one-second timeout.
            coordinator_args += ['-p', 'input_timeout:=15.0']
        start(coordinator_args, 'coordinator.log')
        wait_for(lambda: w._ros_node.converter_param_client.service_is_ready())
        w._selected_pcd = pcd
        w.pcd_edit.setText(str(pcd))
        w._preview_pcd()
        w._convert_to_octomap()
        wait_for(lambda: 'occupied' in w._layer_data and 'traversable' in w._layer_data and
                 len(w._layer_data['traversable'][0]) > 0)
        occupied = w._layer_data['occupied'][0]
        traversable = w._layer_data['traversable'][0]
        assert np.ptp(traversable[:, 2]) > 1.0, 'Upper floor omitted from display'
        raw = np.asarray(w._working_cloud.points)
        expected = set(map(tuple, np.unique(np.floor(raw / .1).astype(int), axis=0)))
        displayed = set(map(tuple, np.floor(occupied.astype(float) / .1).astype(int)))
        assert expected == displayed, f'Voxel coverage mismatch: missing={len(expected-displayed)}, extra={len(displayed-expected)}'
        floor_pick = (args.goal[0], args.goal[1], args.goal[2] - .3)
        target = w._snap_pick_to_cell(floor_pick, 'occupied')
        assert target and abs(target[2] - args.goal[2]) < .21, 'Floor point was not converted to body height'
        assert w._snap_pick_to_cell((args.goal[0], args.goal[1], args.goal[2] + 10), 'occupied') is None, 'Snapped between floors'
        wait_for(lambda: w._ros_node.cancel_client.service_is_ready())
        w._submit_pick('start', origin)
        wait_for(lambda: len(state['starts']) > 0)
        wait_for(lambda: state['reachable'] is not None and 'reachable' in w._layer_data and
                 len(w._layer_data['reachable'][0]) > 0)
        reachable = w._layer_data['reachable'][0]
        assert np.min(np.linalg.norm(reachable - np.asarray(target), axis=1)) < .21, \
            'Main upper floor was omitted from the start-connected layer'
        if not args.map_path:
            assert np.max(reachable[:, 2]) > 1.2, 'Reachable layer did not cross the stairs'
            assert np.max(reachable[:, 0]) < 8.5, 'Disconnected upper platform leaked into reachable layer'
            assert len(reachable) < len(traversable), 'Reachable layer did not exclude any isolated candidates'
            isolated = w._snap_pick_to_cell((9.5, 0., 1.2), 'occupied')
            assert isolated is not None, 'Manual mode no longer exposes the isolated candidate'
        w._submit_pick('goal', target)
        wait_for(lambda: state['path'] is not None and len(state['path'].poses) > 2)
        assert not state['nav_goals'] and (state['local'] is None or not state['local'].poses), 'Manual preview started navigation'
        manual_points = len(state['path'].poses)

        # Exercise the actual VTK mouse-picking handler against the upper layer.
        if not args.map_path:  # The synthetic upper landing is unoccluded.
            renderer = w._octomap_renderer
            renderer.SetWorldPoint(*target, 1.0)
            renderer.WorldToDisplay()
            x, y, _ = renderer.GetDisplayPoint()
            interactor = w.octomap_vtk_widget.GetRenderWindow().GetInteractor()
            interactor.SetEventInformation(int(x), int(y))
            w._set_pick_mode('goal')
            w._on_octomap_left_button_press(interactor, 'LeftButtonPressEvent')
            assert w._pick_mode is None, f'Mouse pick failed: {w.status_label.text()}'
        # QWidget.grab does not capture native VTK OpenGL children reliably.
        capture = vtk.vtkWindowToImageFilter()
        capture.SetInput(w.octomap_vtk_widget.GetRenderWindow())
        capture.ReadFrontBufferOff()
        capture.Update()
        writer = vtk.vtkPNGWriter()
        writer.SetFileName(str(tmp / 'octomap.png'))
        writer.SetInputConnection(capture.GetOutputPort())
        writer.Write()

        wait_for(w._ros_node.localization_valid)
        w.mode_combo.setCurrentIndex(1)
        w._set_pick_mode('goal')
        assert not w._ros_node.reachable_pending, 'Goal button requested blocking reachability work'
        # A map invalidation cancels the pending request and removes the old
        # layer; a later request still needs a matching token.
        invalidated = Marker()
        invalidated.action = Marker.DELETE
        w._ros_node._on_reachable_traversable(invalidated)
        assert not w._ros_node.reachable_pending and w._ros_node._latest_reachable is None, \
            'Map invalidation left a stale reachable request active'
        post_delete_stale = Marker()
        post_delete_stale.type = Marker.CUBE_LIST
        post_delete_stale.header.stamp.sec = 1
        post_delete_stale.points.append(PointStamped().point)
        w._ros_node._on_reachable_traversable(post_delete_stale)
        assert w._ros_node._latest_reachable is None, \
            'A stale layer was accepted after map invalidation'
        w._set_pick_mode('goal')
        # Reachability remains an optional display with token protection, not
        # a prerequisite for selection. Explicitly refresh it for this test.
        w._request_reachable_from_robot(force=True)
        # A delayed transient-local result from the manual start must not be
        # accepted as the result for this navigation start request.
        expected = w._ros_node._expected_reachable_token
        assert expected is not None, 'Navigation start did not create a reachability token'
        stale = Marker()
        stale.type = Marker.CUBE_LIST
        stale.header.stamp.sec = expected[0]
        stale.header.stamp.nanosec = (expected[1] + 1) % 1_000_000_000
        if stale.header.stamp.nanosec == expected[1]:
            stale.header.stamp.sec += 1
        w._ros_node._on_reachable_traversable(stale)
        assert w._ros_node.reachable_pending, 'A stale reachable layer satisfied a newer display request'
        assert w._snap_pick_to_cell(target, 'traversable') is not None
        if not args.map_path:
            renderer.SetWorldPoint(*target, 1.0)
            renderer.WorldToDisplay()
            x, y, _ = renderer.GetDisplayPoint()
            interactor.SetEventInformation(int(x), int(y))
            w._on_octomap_left_button_press(interactor, 'LeftButtonPressEvent')
            assert w._pick_mode is None, 'Pending reachability blocked mouse selection'
            assert w._ros_node.goal_wait_started is not None
            w._ros_node.goal_wait_started = time.monotonic() - 61.
            w._spin_ros_once()
            assert '60 秒' in w.navigation_label.text(), 'Missing long-wait feedback'
        wait_for(lambda: not w._ros_node.reachable_pending and
                 'reachable' in w._layer_data and len(w._layer_data['reachable'][0]) > 0)
        if not args.map_path:
            assert w._snap_pick_to_cell((9.5, 0., 1.2), 'occupied') is not None, \
                'GUI still requires start-connected targets before planning'
        assert w._snap_pick_to_cell(target, 'traversable') is not None, \
            'Navigation mode rejected a connected upper-floor target'
        w._pick_mode = None
        w._submit_pick('goal', target)
        wait_for(lambda: bool(state['nav_goals']) and state['local'] is not None and len(state['local'].poses) > 2)
        assert state['local'].header.frame_id == 'camera_init'
        assert np.allclose([state['starts'][-1].point.x, state['starts'][-1].point.y,
                            state['starts'][-1].point.z], origin), 'Navigation start did not use localization'
        local_points = len(state['local'].poses)
        if not args.map_path:
            isolated = w._snap_pick_to_cell((9.5, 0., 1.2), 'occupied')
            w._submit_pick('goal', isolated)
            wait_for(lambda: '目标不可达' in w._ros_node.goal_feedback)
            assert state['local'] is not None and not state['local'].poses, 'Unreachable goal retained route'
            w._cancel_navigation()
            wait_for(lambda: w._ros_node.goal_feedback == '导航已取消。')
        w.mode_combo.setCurrentIndex(0)
        wait_for(lambda: state['local'] is not None and not state['local'].poses)
        ready = False
        # On the large-map fixture the GUI may already consider its cached
        # pose old before it has processed the explicit false readiness event.
        # Wait for that event: navigation publication allows a short cached
        # pose window, while the coordinator independently keeps its 1 s gate.
        wait_for(lambda: not w._ros_node.localization_ready)
        assert not w._ros_node.localization_valid(max_age=15.0)
        count = len(state['nav_goals'])
        w.mode_combo.setCurrentIndex(1)
        w._submit_pick('goal', target)
        for _ in range(20): step()
        assert len(state['nav_goals']) == count, 'Invalid localization accepted'
        ok, message = w._ros_node.save_package(str(tmp / 'saved_map'), False)
        assert ok, message
        print(json.dumps({'result': 'PASS', 'occupied_voxels': len(occupied),
                          'traversable_cells': len(traversable), 'manual_path_points': manual_points,
                          'localized_path_points': local_points, 'mouse_pick': not bool(args.map_path),
                          'reachable_cells': len(reachable), 'reachable_layer': True,
                          'pick_while_reachable_pending': not bool(args.map_path),
                          'long_wait_feedback_and_unreachable_rejection': not bool(args.map_path),
                          'cancel_and_invalid_localization': True, 'save_package': True,
                          'artifacts': str(tmp)}))
    finally:
        w.close()
        n.destroy_node()
        rclpy.shutdown()
        for p in processes:
            if p.poll() is None: os.killpg(p.pid, signal.SIGINT)
        for p in processes:
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait(timeout=5)
        for log in logs: log.close()


if __name__ == '__main__':
    main()
