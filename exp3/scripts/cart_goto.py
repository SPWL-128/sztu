#!/usr/bin/env python3
"""实验三：闭环驱动小车（发布 /cart/cmd_vel）行驶到目标点。

用法:
  cart_goto.py --x 9 --y -8                 # 世界坐标（cart_odom 原点=世界原点）
  cart_goto.py --fwd 3.0 --left 0.5         # 相对机器狗（go2）当前位置与朝向
  cart_goto.py --x 2.2 --y 0 --speed 1.0 --timeout 40
  cart_goto.py --print-odom                 # 打印小车当前 odom 位姿

说明：小车带 planar-move 插件，teleport 会被插件回写；驱动最稳。
停止判定：距目标 < 0.15 m 或超时；结束时发 0.5 s 零速度。
"""
import argparse
import math
import os
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

POSE_POS_RE = re.compile(
    r"pose\s*\{\s*position\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)"
)
POSE_ORI_RE = re.compile(
    r"orientation\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)\s*w:\s*([-\d.eE+]+)"
)


def dog_pose(model="go2"):
    try:
        out = subprocess.run(
            ["gz", "model", "-m", model, "-i"], capture_output=True, text=True, timeout=3.0
        ).stdout
    except Exception:
        return None
    pos = POSE_POS_RE.search(out)
    ori = POSE_ORI_RE.search(out)
    if not pos or not ori:
        return None
    x, y, _z = (float(v) for v in pos.groups())
    qx, qy, qz, qw = (float(v) for v in ori.groups())
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return x, y, yaw


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class CartGoto(Node):
    def __init__(self):
        super().__init__("exp3_cart_goto")
        self.pose = None
        self.pub = self.create_publisher(Twist, "/cart/cmd_vel", 10)
        self.create_subscription(Odometry, "/cart/odom", self._on_odom, 10)

    def _on_odom(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        self.pose = (position.x, position.y, yaw)

    def wait_odom(self, timeout=10.0):
        end = time.time() + timeout
        while rclpy.ok() and self.pose is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
        return self.pose

    def stop(self):
        stop = Twist()
        for _ in range(10):
            self.pub.publish(stop)
            time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--fwd", type=float, help="相对机器狗：前方距离（米）")
    parser.add_argument("--left", type=float, default=0.0, help="相对机器狗：左侧偏移（米）")
    parser.add_argument("--speed", type=float, default=1.0, help="最大速度 m/s")
    parser.add_argument("--timeout", type=float, default=60.0, help="超时秒数")
    parser.add_argument("--print-odom", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = CartGoto()
    pose = node.wait_odom()
    if pose is None:
        raise SystemExit("/cart/odom 无数据（小车未生成？）")

    if args.print_odom:
        print(f"cart: x={pose[0]:.3f} y={pose[1]:.3f} yaw={pose[2]:.3f}")
        node.destroy_node()
        rclpy.shutdown()
        return

    if args.fwd is not None:
        dog = dog_pose()
        if dog is None:
            raise SystemExit("读不到机器狗位姿")
        tx = dog[0] + args.fwd * math.cos(dog[2]) - args.left * math.sin(dog[2])
        ty = dog[1] + args.fwd * math.sin(dog[2]) + args.left * math.cos(dog[2])
        print(f"目标=相对狗({dog[0]:.2f},{dog[1]:.2f},{dog[2]:.2f}) 前方{args.fwd:.2f} 左侧{args.left:.2f} -> 世界({tx:.2f},{ty:.2f})")
    elif args.x is not None and args.y is not None:
        tx, ty = args.x, args.y
        print(f"目标=世界({tx:.2f},{ty:.2f})")
    else:
        raise SystemExit("请给出 --x/--y 或 --fwd")

    t0 = time.time()
    last_report = 0.0
    ok = False
    while rclpy.ok() and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        x, y, yaw = node.pose
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < 0.15:
            ok = True
            break
        bearing = wrap(math.atan2(dy, dx) - yaw)
        cmd = Twist()
        cmd.angular.z = max(-1.2, min(1.2, 1.5 * bearing))
        if abs(bearing) < 1.0:
            cmd.linear.x = min(args.speed, 0.8 * dist)
        node.pub.publish(cmd)
        if time.time() - last_report > 1.0:
            last_report = time.time()
            print(f"  t={time.time()-t0:4.1f}s pos=({x:6.2f},{y:6.2f}) 距离={dist:5.2f} 方位误差={bearing:+.2f}")
        time.sleep(0.05)

    node.stop()
    x, y, _ = node.pose
    print(f"完成={ok}  终点=({x:.2f},{y:.2f})  用时={time.time()-t0:.1f}s")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
