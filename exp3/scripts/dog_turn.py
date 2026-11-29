#!/usr/bin/env python3
"""实验三：闭环转动机器狗朝向（发布 /cmd_vel_keyboard，经 mux 键盘优先通道）。

用法:
  dog_turn.py --yaw 0                  # 转到世界系朝向 0 rad（面向 +X）
  dog_turn.py --yaw 3.1416 --rate 0.5  # 掉头

说明：从 gz 读机器狗位姿闭环，|误差| < 0.06 rad 即停；结束时发 0.5 s 零速度。
注意：命令必须比 mux 的键盘超时（0.25s）更快地持续发布，否则会被判过期，
所以这里用 20Hz 定时器发布、主循环只负责更新目标角速度。
"""
import argparse
import math
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

POSE_POS_RE = re.compile(
    r"pose\s*\{\s*position\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)"
)
POSE_ORI_RE = re.compile(
    r"orientation\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)\s*w:\s*([-\d.eE+]+)"
)


def dog_yaw(model="go2"):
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
    qx, qy, qz, qw = (float(v) for v in ori.groups())
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class DogTurn(Node):
    def __init__(self, topic: str = "/cmd_vel_keyboard"):
        super().__init__("exp3_dog_turn")
        self.pub = self.create_publisher(Twist, topic, 10)
        self.wz = 0.0
        self.create_timer(0.05, self._tick)

    def _tick(self):
        cmd = Twist()
        cmd.angular.z = self.wz
        self.pub.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--yaw", type=float, required=True, help="目标朝向（rad，世界系）")
    parser.add_argument("--rate", type=float, default=0.5, help="旋转角速度上限 rad/s")
    parser.add_argument("--timeout", type=float, default=40.0)
    parser.add_argument("--model", default="go2")
    parser.add_argument("--topic", default="/cmd_vel_keyboard",
                        help="速度话题：跟踪栈在跑时走键盘通道；纯仿真（无 mux）时用 /cmd_vel")
    args = parser.parse_args()

    rclpy.init()
    node = DogTurn(args.topic)
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    t0 = time.time()
    ok = False
    yaw = None
    error = None
    while time.time() - t0 < args.timeout:
        yaw = dog_yaw(args.model)
        if yaw is None:
            raise SystemExit("读不到机器狗位姿")
        # 实测标定：+0.6 rad/s 指令约产生 +0.4~0.5 rad/s 实际偏航，符号一致。
        error = wrap(args.yaw - yaw)
        if abs(error) < 0.06:
            ok = True
            break
        node.wz = max(-args.rate, min(args.rate, 1.2 * error))
        time.sleep(0.02)

    node.wz = 0.0
    time.sleep(0.6)
    print(f"完成={ok}  当前 yaw={yaw:+.3f} 目标={args.yaw:+.3f} 误差={error:+.3f}  用时={time.time()-t0:.1f}s")
    executor.shutdown()
    thread.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
