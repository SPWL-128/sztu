#!/usr/bin/env python3
"""实验二：记录 3D 定位（open3d_loc）的估计位姿与仿真真值的偏差。

订阅 /localization_3d（map 系下 base_link 位姿，只有 ICP 收敛后才发布）、
/localization_3d_confidence（配准 fitness）与 /odom/ground_truth（world 系真值，
建图起点即 world 原点，所以 map≈world）。

输出 CSV: t, est_x, est_y, est_yaw, gt_x, gt_y, gt_yaw, pos_err, yaw_err, confidence

用法:
  python3 scripts/loc_monitor3d.py --duration 90 --out notes/loc3d_first.csv
"""
import argparse
import csv
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class LocMonitor3D(Node):
    def __init__(self):
        super().__init__('exp2_loc_monitor_3d')
        self.est = None
        self.est_stamp = 0.0
        self.gt = None
        self.gt_stamp = 0.0
        self.conf = None
        self.conf_stamp = 0.0
        self.create_subscription(PoseStamped, '/localization_3d', self.on_est, 20)
        self.create_subscription(Odometry, '/odom/ground_truth', self.on_gt, 20)
        self.create_subscription(Float32, '/localization_3d_confidence',
                                 self.on_conf, 20)

    def on_est(self, m):
        p = m.pose
        self.est = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.est_stamp = time.time()

    def on_gt(self, m):
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.gt_stamp = time.time()

    def on_conf(self, m):
        self.conf = float(m.data)
        self.conf_stamp = time.time()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=90.0)
    ap.add_argument('--rate', type=float, default=5.0)
    args = ap.parse_args()

    rclpy.init()
    node = LocMonitor3D()
    rows = []
    start = time.time()
    period = 1.0 / args.rate
    while time.time() - start < args.duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=period)
        if node.est is None or node.gt is None:
            continue
        ex, ey, eyaw = node.est
        gx, gy, gyaw = node.gt
        pos_err = math.hypot(ex - gx, ey - gy)
        yaw_err = abs(wrap(eyaw - gyaw))
        rows.append([time.time() - start, ex, ey, eyaw, gx, gy, gyaw,
                     pos_err, yaw_err,
                     '' if node.conf is None else node.conf])
        time.sleep(period)

    with open(args.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'est_x', 'est_y', 'est_yaw', 'gt_x', 'gt_y', 'gt_yaw',
                    'pos_err', 'yaw_err', 'confidence'])
        w.writerows(rows)

    if rows:
        errs = [r[7] for r in rows]
        yerrs = [r[8] for r in rows]
        n = len(errs)
        mean = sum(errs) / n
        rmse = math.sqrt(sum(e * e for e in errs) / n)
        print(f'样本数={n}  位置误差: 均值={mean:.4f}m 最大={max(errs):.4f}m '
              f'RMSE={rmse:.4f}m')
        print(f'          角度误差: 均值={math.degrees(sum(yerrs)/n):.3f}deg '
              f'最大={math.degrees(max(yerrs)):.3f}deg')
    else:
        print('未采集到样本（/localization_3d 一直没发布，说明 ICP 没收敛）')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
