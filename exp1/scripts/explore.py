#!/usr/bin/env python3
"""实验一拓展：基于前沿(frontier)的自主探索 + 覆盖记忆。

在 SLAM+Nav2(slam:=True) 模式下运行：节点读取 /map，找出“已知自由区域”与
“未知区域”的边界前沿，聚类后选择最近的可达前沿作为目标点，交由 Nav2 导航，
不断扩展地图；同时记忆已到达/失败的前沿，当连续多次找不到可用前沿时判定
探索完成并停止。

用法:
  explore.py [--min-frontier 6] [--min-clear 0.25] [--max-goals 40] [--goal-timeout 60]
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from scipy import ndimage

import tf2_ros


class Explorer(Node):
    def __init__(self, args):
        super().__init__('exp1_explorer')
        self.args = args
        self.grid = None
        self.meta = None
        self.coverage = set()       # 已到访栅格（覆盖记忆）
        self.attempted = set()      # 已尝试/失败的目标栅格
        self.busy = False
        self.goals_done = 0
        self.empty_ticks = 0
        self.start = time.time()
        self.finished = False
        self.goal_id = 0            # 目标序号：用于忽略迟到的回调
        self.goal_start = 0.0
        self.current_handle = None
        self.current_cluster = []

        qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.timer = self.create_timer(args.period, self.tick)
        self.get_logger().info('探索节点已启动，等待 /map 与 Nav2 ...')

    # ---------- 回调 ----------
    def on_map(self, msg):
        self.meta = msg.info
        self.grid = np.array(msg.data, dtype=np.int16).reshape(
            msg.info.height, msg.info.width)

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
            tr = t.transform.translation
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            return tr.x, tr.y, yaw
        except Exception:
            return None

    def cell_to_world(self, j, i):
        info = self.meta
        x = info.origin.position.x + (i + 0.5) * info.resolution
        y = info.origin.position.y + (j + 0.5) * info.resolution
        return x, y

    # ---------- 探索主循环 ----------
    def tick(self):
        if self.finished or self.grid is None:
            return
        if self.busy:
            self.check_goal_deadline()
            return
        if self.goals_done >= self.args.max_goals:
            self.finish('达到最大目标数')
            return
        if time.time() - self.start > self.args.timeout:
            self.finish('超时')
            return
        pose = self.robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose
        res = self.meta.resolution
        ri = int((rx - self.meta.origin.position.x) / res)
        rj = int((ry - self.meta.origin.position.y) / res)
        # 覆盖记忆：标记机器人周围已知栅格
        for dj in range(-4, 5):
            for di in range(-4, 5):
                self.coverage.add((rj + dj, ri + di))

        grid = self.grid
        free = grid == 0
        unknown = grid < 0
        known = grid >= 0
        # 地图太小（刚启动），先等待，避免过早判定完成
        if int(known.sum()) < self.args.min_known_cells:
            return
        if not unknown.any():
            self.finish('地图已无未知区域')
            return
        frontier = free & ndimage.binary_dilation(unknown, iterations=1)
        labels, n = ndimage.label(frontier, structure=np.ones((3, 3)))
        if n == 0:
            self.note_empty('无前沿')
            return
        # 到最近障碍/未知的距离，用于在簇内选最深(最安全)的栅格作目标
        dist = ndimage.distance_transform_edt(free) * res

        candidates = []
        h, w = grid.shape
        half = max(2, int(0.8 / res))  # 在前沿质心附近 0.8m 的已知自由区内找最深处
        for idx, sl in enumerate(ndimage.find_objects(labels), start=1):
            ys, xs = np.where(labels[sl] == idx)
            if len(xs) < self.args.min_frontier:
                continue
            yy = sl[0].start + ys
            xx = sl[1].start + xs
            # 前沿簇质心
            cy = int(np.clip(yy.mean(), 0, h - 1))
            cx = int(np.clip(xx.mean(), 0, w - 1))
            # 在质心邻域已知自由区内选净空最大(最安全)的栅格
            y0, y1 = max(0, cy - half), min(h, cy + half + 1)
            x0, x1 = max(0, cx - half), min(w, cx + half + 1)
            sub = dist[y0:y1, x0:x1]
            sub = np.where(free[y0:y1, x0:x1], sub, -1.0)
            k = int(np.argmax(sub))
            gy, gx = np.unravel_index(k, sub.shape)
            cy, cx = y0 + int(gy), x0 + int(gx)
            if sub[gy, gx] < self.args.min_clear or not free[cy, cx]:
                continue
            if (cy, cx) in self.attempted:
                continue
            wx, wy = self.cell_to_world(cy, cx)
            d = math.hypot(wx - rx, wy - ry)
            candidates.append((d, cy, cx, wx, wy, len(xs), (yy, xx)))

        if not candidates:
            self.note_empty('暂无可达前沿')
            return
        self.empty_ticks = 0
        candidates.sort(key=lambda c: c[0])
        d, cy, cx, wx, wy, size, cells = candidates[0]
        self.get_logger().info(
            f'选择前沿: world=({wx:.2f},{wy:.2f}) 距离={d:.2f} 大小={size} '
            f'已到达={self.goals_done}')
        self.send_goal(wx, wy, cy, cx, ryaw,
                       list(zip(cells[0].tolist(), cells[1].tolist())))

    def note_empty(self, why):
        self.empty_ticks += 1
        self.get_logger().info(
            f'{why} (连续 {self.empty_ticks}/{self.args.empty_patience})')
        if self.empty_ticks >= self.args.empty_patience:
            self.finish(f'{why}，判定探索完成')

    # ---------- 目标管理 ----------
    def blacklist_cell(self, cy, cx):
        r = max(1, int(self.args.blacklist_radius / self.meta.resolution))
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                self.attempted.add((cy + dy, cx + dx))

    def blacklist_cluster(self):
        for cy, cx in self.current_cluster:
            self.attempted.add((cy, cx))
        self.current_cluster = []

    def check_goal_deadline(self):
        """目标长时间不结束时取消并换点，避免永远卡在同一个目标上。"""
        if time.time() - self.goal_start < self.args.goal_timeout:
            return
        if self.current_handle is not None:
            self.get_logger().warn(
                f'目标 {self.args.goal_timeout:.0f}s 未完成，取消并换下一个前沿')
            self.current_handle.cancel_goal_async()
            self.blacklist_cluster()
        self.current_handle = None
        self.busy = False
        self.goal_id += 1

    def send_goal(self, x, y, cy, cx, yaw, cluster):
        self.busy = True
        self.goal_id += 1
        gid = self.goal_id
        self.goal_start = time.time()
        self.current_handle = None
        self.current_cluster = cluster
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        # 终点朝向取机器人当前朝向：建图/探索不关心到达时的姿态，
        # 固定 yaw=0 会让机器狗到目标点后原地转向，容易卡住不动。
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        if not self.client.wait_for_server(timeout_sec=3.0):
            self.busy = False
            return
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal_response(f, gid, cy, cx))

    def on_goal_response(self, future, gid, cy, cx):
        if gid != self.goal_id:
            return
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f'目标发送失败: {exc}')
            self.busy = False
            return
        if handle is None or not handle.accepted:
            self.get_logger().warn('目标被拒绝')
            self.attempted.add((cy, cx))
            self.busy = False
            return
        self.current_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_goal_result(f, gid, cy, cx))

    def on_goal_result(self, future, gid, cy, cx):
        if gid != self.goal_id:
            return
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warn(f'未拿到目标结果: {exc}，按失败处理')
            status = None
        self.goals_done += 1
        if status == 4:
            self.get_logger().info(f'到达前沿 ({cx},{cy})')
        else:
            self.get_logger().warn(f'前沿失败 status={status}，加入黑名单')
        # 无论成功/失败，把目标点邻域与该前沿整簇加入黑名单：
        # 若到达后该前沿仍未清除（说明被遮挡/不可达），避免反复重选同一目标。
        self.blacklist_cell(cy, cx)
        self.blacklist_cluster()
        self.busy = False
        self.current_handle = None

    def finish(self, reason):
        self.finished = True
        self.timer.cancel()
        self.get_logger().info(
            f'探索结束: {reason} (已到达 {self.goals_done} 个目标)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--min-frontier', type=int, default=6)
    ap.add_argument('--min-clear', type=float, default=0.30)
    ap.add_argument('--min-known-cells', type=int, default=300)
    ap.add_argument('--empty-patience', type=int, default=5)
    ap.add_argument('--blacklist-radius', type=float, default=0.8)
    ap.add_argument('--period', type=float, default=2.0)
    ap.add_argument('--max-goals', type=int, default=40)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--goal-timeout', type=float, default=60.0)
    args = ap.parse_args()

    rclpy.init()
    node = Explorer(args)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.finished = True
    node.get_logger().info(
        f'探索进程退出，共到达 {node.goals_done} 个前沿目标')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
