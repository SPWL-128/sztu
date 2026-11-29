#!/usr/bin/env python3
"""实验4：等价于在键盘窗口按 P —— 向 /go2_piper/pick_confirm 发布 Bool(True)。

协调器在收到桌前导航到站后会发布 WAITING_FOR_PICK_CONFIRM；
本脚本持续发布确认（默认 5 s），可让抓取流程无需人工按键即可继续。

用法:
  python3 scripts/pick_confirm.py               # 立即发 5 s
  python3 scripts/pick_confirm.py --delay 8 --duration 6
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--delay', type=float, default=0.0, help='发布前等待秒数')
    ap.add_argument('--duration', type=float, default=5.0, help='持续发布秒数')
    ap.add_argument('--period', type=float, default=0.5)
    args = ap.parse_args()

    rclpy.init()
    node = Node('exp4_pick_confirm')
    pub = node.create_publisher(Bool, '/go2_piper/pick_confirm', 10)

    start = time.time()
    while rclpy.ok() and time.time() - start < args.delay:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.get_logger().info('发布 /go2_piper/pick_confirm = true')
    end = time.time() + args.duration
    while rclpy.ok() and time.time() < end:
        pub.publish(Bool(data=True))
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(args.period)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
