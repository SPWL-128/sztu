#!/usr/bin/env python3
"""实验一：按顺序向 Nav2 发送多个导航目标点（NavigateToPose）。

用法:
  nav_goal_sequence.py "x1 y1 yaw1" "x2 y2 yaw2" ...

用于自动建图（配合 SLAM 模式 Nav2）或自动漫游。
会等待每个目标结束，并打印结果。
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class GoalSender(Node):
    def __init__(self):
        super().__init__('exp2_nav_goal_sender')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def wait_server(self, timeout=60.0):
        return self.client.wait_for_server(timeout_sec=timeout)

    def send(self, x, y, yaw, timeout=180.0):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.get_logger().info(f'发送目标点: x={x:.2f} y={y:.2f} yaw={yaw:.2f}')
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn('目标被拒绝')
            return False
        result_future = handle.get_result_async()
        start = time.time()
        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.time() - start > timeout:
                self.get_logger().warn('目标超时，取消')
                handle.cancel_goal_async()
                return False
        status = result_future.result().status
        self.get_logger().info(f'目标结束 status={status}')
        return status == 4  # STATUS_SUCCEEDED


def main():
    if len(sys.argv) < 2:
        print('用法: nav_goal_sequence.py "x y yaw" ...')
        sys.exit(1)
    waypoints = []
    for arg in sys.argv[1:]:
        parts = arg.split()
        x, y = float(parts[0]), float(parts[1])
        yaw = float(parts[2]) if len(parts) > 2 else 0.0
        waypoints.append((x, y, yaw))

    rclpy.init()
    node = GoalSender()
    if not node.wait_server():
        node.get_logger().error('navigate_to_pose 服务不可用')
        raise SystemExit(2)
    ok = 0
    t_start = time.time()
    for x, y, yaw in waypoints:
        if not rclpy.ok():
            break
        t0 = time.time()
        if node.send(x, y, yaw):
            ok += 1
        node.get_logger().info(
            f'单点耗时 {time.time() - t0:.1f}s  '
            f'累计 {time.time() - t_start:.1f}s  进度 {ok}/{len(waypoints)}')
        time.sleep(1.0)
    node.get_logger().info(
        f'完成 {ok}/{len(waypoints)} 个目标点，总耗时 {time.time() - t_start:.1f}s')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
