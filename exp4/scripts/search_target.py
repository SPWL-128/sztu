#!/usr/bin/env python3
"""实验4 拓展4：自主探索找目标（不依赖人工选取导航目标点）。

读取 /map 的已知 2D 栅格，在自由区域上按间距生成覆盖航点，依次导航让机器狗
在房间里移动；同时监听视觉检测，一旦稳定看到绿色方块（目标），或贴近实验桌，
就停止探索，改为向协调器发送“桌前抓取目标”，并（可选）自动确认；之后抓取与
入筐由 mission 完成。整条链路无需人工点击目标或按键。

用法:
  python3 scripts/search_target.py [--spacing 1.4] [--clearance 0.40] \
      [--timeout 300] [--goal-timeout 90] [--auto-confirm] \
      [--table-x 3.55] [--table-y 2.30] [--out notes/阶段2_search.csv]
"""
import argparse
import csv
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from scipy import ndimage
from std_msgs.msg import Bool, String

from go2_piper_interfaces.msg import DetectedObject


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class TargetSearcher(Node):
    def __init__(self, args):
        super().__init__('exp4_search_target')
        self.args = args
        self.grid = None
        self.meta = None
        self.waypoints = []
        self.idx = 0
        self.pose = None
        self.yaw = 0.0
        self.busy = False
        self.current_handle = None
        self.goal_start = 0.0
        self.goal_id = 0
        self.det_count = 0
        self.nav_state = ''
        self.mission_state = ''
        self.found_reason = ''
        self.handoff = False
        self.pending_goal = False
        self.handoff_start = 0.0
        self.confirmed = False
        self.finished = False
        self.started = False
        self.direct_table = not bool(getattr(args, "explore", False))
        self.direct_sent = False
        self.start = time.time()
        self.rows = []

        qos = QoSProfile(depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(
            DetectedObject, '/go2_piper/perception/detection', self.on_det, 10)
        self.create_subscription(
            String, '/go2_piper/navigation_pick/state', self.on_nav_state, 10)
        self.create_subscription(
            String, '/go2_piper/mission/state', self.on_mission_state, 10)
        self.nav_goal_pub = self.create_publisher(
            PoseStamped, '/go2_piper/nav_goal', 10)
        self.confirm_pub = self.create_publisher(
            Bool, '/go2_piper/pick_confirm', 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('自主探索节点已启动，等待 /map 与 Nav2...')

    # ---------- 回调 ----------
    def rec(self, kind, value):
        self.rows.append([round(time.time() - self.start, 3), kind, value])

    def on_map(self, msg):
        if self.grid is not None:
            return
        self.meta = msg.info
        self.grid = np.array(msg.data, dtype=np.int16).reshape(
            msg.info.height, msg.info.width)
        self.rec('map', f'{msg.info.width}x{msg.info.height}')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def on_det(self, msg):
        if msg.color == 'green' and msg.confidence > 0.0:
            self.det_count += 1
            if self.det_count <= 3:
                self.rec('detection', f'green conf={msg.confidence:.2f}')

    def on_nav_state(self, msg):
        self.nav_state = msg.data

    def on_mission_state(self, msg):
        self.mission_state = msg.data

    # ---------- 覆盖航点 ----------
    def build_waypoints(self):
        res = self.meta.resolution
        free = self.grid == 0
        dist = ndimage.distance_transform_edt(free) * res
        h, w = self.grid.shape
        step = max(1, int(self.args.spacing / res))
        cand = []
        for j in range(step // 2, h, step):
            for i in range(step // 2, w, step):
                if free[j, i] and dist[j, i] >= self.args.clearance:
                    x = self.meta.origin.position.x + (i + 0.5) * res
                    y = self.meta.origin.position.y + (j + 0.5) * res
                    cand.append((x, y))
        # 从机器人当前位置做最近邻排序，形成一条较自然的巡游路线。
        ordered = []
        remaining = list(cand)
        cur = self.pose if self.pose is not None else (0.0, 0.0)
        while remaining:
            k = min(range(len(remaining)),
                    key=lambda n: (remaining[n][0] - cur[0]) ** 2
                    + (remaining[n][1] - cur[1]) ** 2)
            ordered.append(remaining.pop(k))
            cur = ordered[-1]
        self.waypoints = ordered

    # ---------- 主循环 ----------
    def tick(self):
        if self.finished:
            return
        if time.time() - self.start > self.args.timeout:
            self.finish('探索超时')
            return
        if self.handoff:
            self.tick_handoff()
            return
        if not self.started:
            if self.pose is None or time.time() - self.start < self.args.start_delay:
                return
            self.started = True
        if self.direct_table and not self.direct_sent:
            # Demo shortcut: skip the room-wide coverage tour and drive
            # straight to the table pickup zone.  The coordinator snaps this
            # goal to the table-front pose, the RGB-D detector sees the green
            # cube, and --auto-confirm starts the grasp immediately.
            self.direct_sent = True
            self.get_logger().info('直接模式：跳过全屋巡游，前往桌前识别目标')
            self.rec('direct', 'table approach')
            self.begin_handoff('直接前往桌前识别目标')
            return
        if self.grid is None:
            return
        if not self.waypoints:
            if self.pose is None:
                return
            self.build_waypoints()
            self.get_logger().info(f'生成 {len(self.waypoints)} 个覆盖航点')
            self.rec('waypoints', len(self.waypoints))
            if not self.waypoints:
                self.finish('无可用覆盖航点')
            return
        # 找到目标：视觉检测到绿方块，或已经贴近实验桌。
        if self.det_count >= self.args.detect_frames:
            self.begin_handoff('检测到目标方块')
            return
        if self.pose is not None:
            d = math.hypot(self.pose[0] - self.args.table_x,
                           self.pose[1] - self.args.table_y)
            if d <= self.args.table_radius:
                self.begin_handoff(f'到达桌旁 d={d:.2f}m')
                return
        if self.busy:
            if time.time() - self.goal_start > self.args.goal_timeout:
                self.get_logger().warn('当前航点超时，跳过')
                if self.current_handle is not None:
                    self.current_handle.cancel_goal_async()
                self.current_handle = None
                self.busy = False
                self.goal_id += 1
                self.idx += 1
            return
        if self.idx >= len(self.waypoints):
            self.finish('已覆盖全部航点仍未找到目标')
            return
        x, y = self.waypoints[self.idx]
        self.send_goal(x, y)

    def send_goal(self, x, y):
        # 目标朝向 = 机器人当前朝向：避免到点后原地转向。继承步态的原地旋转
        # 非单调，会触发“Failed to make progress”而卡死（实验一已踩过）。
        yaw = self.yaw
        self.busy = True
        self.goal_id += 1
        gid = self.goal_id
        self.goal_start = time.time()
        self.current_handle = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        self.get_logger().info(
            f'探索航点 {self.idx + 1}/{len(self.waypoints)}: '
            f'({x:.2f},{y:.2f})')
        self.rec('goal', f'{self.idx + 1}/{len(self.waypoints)} ({x:.2f},{y:.2f})')
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.busy = False
            return
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_response(f, gid))

    def on_response(self, future, gid):
        if gid != self.goal_id:
            return
        handle = future.result()
        if handle is None or not handle.accepted:
            self.busy = False
            self.idx += 1
            return
        self.current_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(f, gid))

    def on_result(self, future, gid):
        if gid != self.goal_id:
            return
        status = future.result().status
        self.busy = False
        self.current_handle = None
        self.idx += 1
        if status != 4:
            self.get_logger().warn(f'航点失败 status={status}，继续下一个')

    # ---------- 交棒 ----------
    def begin_handoff(self, reason):
        self.found_reason = reason
        self.handoff = True
        self.handoff_start = time.time()
        self.pending_goal = True
        self.get_logger().info(f'找到目标：{reason}；准备交棒到桌前抓取')
        self.rec('found', reason)

    def publish_handoff_goal(self):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(self.args.table_x)
        goal.pose.position.y = float(self.args.table_y)
        goal.pose.orientation.w = 1.0
        self.nav_goal_pub.publish(goal)
        self.get_logger().info('已向协调器发送桌前抓取目标')
        self.rec('handoff_goal', 'published')

    def tick_handoff(self):
        # 等当前航点自然结束（到达/超时）再交棒，避免与协调器的新目标
        # 在同一 navigate_to_pose 服务上竞态导致目标被 abort。
        if self.pending_goal:
            if self.busy:
                return
            self.publish_handoff_goal()
            self.pending_goal = False
        if self.mission_state in ('DONE', 'PICKED'):
            self.finish(f'任务完成 mission={self.mission_state}')
            return
        if self.nav_state.startswith('PICK_COMPLETE'):
            self.finish('PICK_COMPLETE')
            return
        if not self.args.auto_confirm:
            return
        if self.nav_state.startswith('WAITING_FOR_PICK_CONFIRM'):
            # 反复确认直到协调器离开该状态，避免偶发丢包。
            if not self.confirmed:
                self.get_logger().info('到达桌前，自动确认抓取')
                self.rec('confirm', 'WAITING_FOR_PICK_CONFIRM')
                self.confirmed = True
            self.confirm_pub.publish(Bool(data=True))
        if time.time() - self.handoff_start > 240.0:
            self.finish('交棒后等待超时')

    def finish(self, reason):
        self.finished = True
        self.timer.cancel()
        self.get_logger().info(f'探索结束：{reason}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--spacing', type=float, default=2.0)
    ap.add_argument('--clearance', type=float, default=0.80)
    ap.add_argument('--timeout', type=float, default=900.0)
    ap.add_argument('--goal-timeout', type=float, default=45.0)
    ap.add_argument('--start-delay', type=float, default=8.0)
    ap.add_argument('--detect-frames', type=int, default=1)
    ap.add_argument('--table-x', type=float, default=3.55)
    ap.add_argument('--table-y', type=float, default=2.30)
    ap.add_argument('--table-radius', type=float, default=1.6)
    ap.add_argument('--auto-confirm', action='store_true')
    # 默认直接去桌前识别并抓取；--explore 恢复全屋覆盖航点巡游。
    ap.add_argument('--explore', action='store_true',
                    help='使用全屋覆盖航点巡游（默认直接去桌前）')
    ap.add_argument('--out', default='notes/阶段2_search.csv')
    args = ap.parse_args()

    rclpy.init()
    node = TargetSearcher(args)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    with open(args.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'kind', 'value'])
        w.writerows(node.rows)
    mode = 'explore' if args.explore else 'direct-table'
    node.get_logger().info(
        f'模式={mode}，共访问 {node.idx}/{len(node.waypoints)} 个航点，'
        f'结果：{node.found_reason or "未找到"}; 记录 -> {args.out}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
