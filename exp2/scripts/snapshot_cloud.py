#!/usr/bin/env python3
"""抓取当前 FAST-LIO 的在线点云快照（供离线调试粗配准用）。

用法: python3 scripts/snapshot_cloud.py --out /path/scan.npy --frames 12
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


class Snapper(Node):
    def __init__(self):
        super().__init__('exp2_cloud_snapshot')
        self.chunks = []
        self.create_subscription(PointCloud2, '/cloud_registered',
                                 self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        arr = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                    skip_nans=True)
        if arr.size:
            self.chunks.append(np.asarray(arr, dtype=np.float64).reshape(-1, 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--frames', type=int, default=12)
    ap.add_argument('--timeout', type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = Snapper()
    t0 = time.time()
    while time.time() - t0 < args.timeout and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(node.chunks) >= args.frames:
            break
    if not node.chunks:
        print('没有收到 /cloud_registered')
        return 1
    pts = np.vstack(node.chunks)
    np.save(args.out, pts)
    print(f'保存 {len(node.chunks)} 帧 / {len(pts)} 点到 {args.out}')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
