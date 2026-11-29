#!/usr/bin/env python3
"""实验一拓展：记录 AMCL 定位与真值的偏差，用于定位偏离问题分析。

订阅 /amcl_pose（估计）与 /odom/ground_truth（仿真真值），按固定频率记录
到 CSV（t, amcl_x, amcl_y, amcl_yaw, gt_x, gt_y, gt_yaw, pos_err, yaw_err），
结束后打印统计量（均值/最大/标准差/RMSE）。

用法:
  loc_monitor.py --out notes/loc_err.csv --duration 120
"""
import argparse
import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

import tf2_ros


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class LocMonitor(Node):
    def __init__(self):
        super().__init__('exp1_loc_monitor')
        self.gt = None
        self.gt_stamp = None
        # AMCL 估计位姿用 TF map->base_footprint，按真值时间戳同步查询，
        # 避免查到陈旧变换导致“假偏差”。
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/odom/ground_truth',
                                 self.on_gt, 10)

    def on_gt(self, m):
        self.gt = m.pose.pose
        self.gt_stamp = m.header.stamp

    def amcl_pose(self):
        if self.gt_stamp is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', self.gt_stamp)
            return t.transform.translation, t.transform.rotation
        except Exception:
            return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/home/spwl/week3/exp1/notes/loc_err.csv')
    ap.add_argument('--duration', type=float, default=120.0)
    ap.add_argument('--rate', type=float, default=5.0)
    args = ap.parse_args()

    rclpy.init()
    node = LocMonitor()
    rows = []
    start = time.time()
    period = 1.0 / args.rate
    while time.time() - start < args.duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=period)
        ap = node.amcl_pose()
        if ap is None or node.gt is None:
            continue
        tr, rot = ap
        ax, ay = tr.x, tr.y
        gx, gy = node.gt.position.x, node.gt.position.y
        ayaw = yaw_from_quat(rot)
        gyaw = yaw_from_quat(node.gt.orientation)
        pos_err = math.hypot(ax - gx, ay - gy)
        yaw_err = abs(wrap(ayaw - gyaw))
        rows.append([time.time() - start, ax, ay, ayaw, gx, gy, gyaw,
                     pos_err, yaw_err])
        time.sleep(period)

    with open(args.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'amcl_x', 'amcl_y', 'amcl_yaw', 'gt_x', 'gt_y',
                    'gt_yaw', 'pos_err', 'yaw_err'])
        w.writerows(rows)

    if rows:
        errs = [r[7] for r in rows]
        yerrs = [r[8] for r in rows]
        n = len(errs)
        mean = sum(errs) / n
        rmse = math.sqrt(sum(e * e for e in errs) / n)
        print(f'样本数={n}  位置误差: 均值={mean:.4f}m 最大={max(errs):.4f}m '
              f'RMSE={rmse:.4f}m')
        print(f'          角度误差: 均值={sum(yerrs)/n:.4f}rad '
              f'最大={max(yerrs):.4f}rad')
    else:
        print('未采集到样本')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
