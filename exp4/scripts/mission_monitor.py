#!/usr/bin/env python3
"""实验4：记录抓取任务的状态机 / 检测 / 机身位姿，输出 CSV 供报告引用。

订阅：
  /go2_piper/navigation_pick/state (std_msgs/String)  协调器状态
  /go2_piper/mission/state          (std_msgs/String)  任务状态机
  /go2_piper/wbc/status             (std_msgs/String)  WBC 就绪
  /go2_piper/perception/detection   (DetectedObject)   绿方块检测
  /odom                             (Odometry)         机身位姿

用法:
  python3 scripts/mission_monitor.py --duration 180 --out notes/阶段1_states.csv
"""
import argparse
import csv
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

try:
    from go2_piper_interfaces.msg import DetectedObject
except Exception:  # 允许在未 source 工作空间时给出清晰提示
    DetectedObject = None


class MissionMonitor(Node):
    def __init__(self):
        super().__init__('exp4_mission_monitor')
        self.rows = []
        self.t0 = time.time()
        self.last_wbc_ready = None
        self.last_odom_t = 0.0
        self.create_subscription(
            String, '/go2_piper/navigation_pick/state', self.on_nav, 10)
        self.create_subscription(
            String, '/go2_piper/mission/state', self.on_mission, 10)
        self.create_subscription(
            String, '/go2_piper/wbc/status', self.on_wbc, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        if DetectedObject is not None:
            self.create_subscription(
                DetectedObject, '/go2_piper/perception/detection',
                self.on_det, 10)

    def rec(self, kind, value):
        self.rows.append([round(time.time() - self.t0, 3), kind, value])

    def on_nav(self, msg):
        if not self.rows or self.rows[-1][1] != 'nav' or self.rows[-1][2] != msg.data:
            self.rec('nav', msg.data)

    def on_mission(self, msg):
        if not self.rows or self.rows[-1][1] != 'mission' or self.rows[-1][2] != msg.data:
            self.rec('mission', msg.data)

    def on_wbc(self, msg):
        ready = '"ready": true' in msg.data or '"ready":true' in msg.data
        if ready != self.last_wbc_ready:
            self.last_wbc_ready = ready
            self.rec('wbc_ready', str(ready))

    def on_det(self, msg):
        p = msg.pose.pose.position
        self.rec('detection',
                 f'{msg.color} x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} '
                 f'conf={msg.confidence:.2f}')

    def on_odom(self, msg):
        now = time.time()
        if now - self.last_odom_t < 0.5:
            return
        self.last_odom_t = now
        p = msg.pose.pose.position
        self.rec('odom', f'x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=180.0)
    ap.add_argument('--out', default='notes/exp4_states.csv')
    args = ap.parse_args()

    rclpy.init()
    node = MissionMonitor()
    start = time.time()
    try:
        while rclpy.ok() and time.time() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    with open(args.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'kind', 'value'])
        w.writerows(node.rows)

    states = [r[2] for r in node.rows if r[1] == 'mission']
    print(f'记录 {len(node.rows)} 条 -> {args.out}')
    print(f'mission 状态序列: {states}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
