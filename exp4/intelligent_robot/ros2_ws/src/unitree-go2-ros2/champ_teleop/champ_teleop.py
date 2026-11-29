#!/usr/bin/env python3

from __future__ import print_function

import math
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Pose, Twist
from champ_msgs.msg import Pose as PoseLite
from rclpy.node import Node
from sensor_msgs.msg import Joy
from action_msgs.srv import CancelGoal
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter as RclpyParam


def quaternion_from_euler(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    return [
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        sy * cp * sr + cy * sp * cr,
        sy * cp * cr - cy * sp * sr,
    ]


HELP_MSG = """
\033[1;36m══════════════════════════════════════════\033[0m
\033[1;33m       Go2 键盘控制 (CHAMP)\033[0m
\033[1;36m══════════════════════════════════════════\033[0m

\033[1;32m移动控制:\033[0m
    q   w   e        q/e = 前进+转向
    a   s   d        w = 前进  x = 后退
    z   x   c        a/d = 原地转向  s = 停止

\033[1;32m横向移动 (Shift):\033[0m
    Q       E        Q/E = 前进+横移
    A       D        A/D = 纯横移
    Z       C        Z/C = 后退+横移

\033[1;32m身体姿态:\033[0m
    1/2 = 升高/降低       3/4 = 左倾/右倾 (roll)
    5/6 = 前俯/后仰 (pitch)   7/8 = 左转/右转头 (yaw)
    0   = 姿态归零

\033[1;32m速度调整:\033[0m
    r/t = 全部速度 +/-10%%
    f/g = 线速度   +/-10%%
    v/b = 角速度   +/-10%%

\033[1;32m导航控制:\033[0m
    p   = 取消当前导航

\033[1;31mCTRL-C 退出\033[0m
"""

# (linear.x, linear.y, linear.z, angular.z)
VELOCITY_BINDINGS = {
    'w': ( 1,  0, 0,  0),
    'e': ( 1,  0, 0, -1),
    'd': ( 0,  0, 0, -1),
    'c': (-1,  0, 0, -1),
    'x': (-1,  0, 0,  0),
    'z': (-1,  0, 0,  1),
    'a': ( 0,  0, 0,  1),
    'q': ( 1,  0, 0,  1),
    # Shift = 横移模式
    'E': ( 1, -1, 0,  0),
    'D': ( 0, -1, 0,  0),
    'C': (-1, -1, 0,  0),
    'Q': ( 1,  1, 0,  0),
    'A': ( 0,  1, 0,  0),
    'Z': (-1,  1, 0,  0),
}

# (speed_mult, turn_mult)
SPEED_BINDINGS = {
    'r': (1.1, 1.1),
    't': (0.9, 0.9),
    'f': (1.1, 1.0),
    'g': (0.9, 1.0),
    'v': (1.0, 1.1),
    'b': (1.0, 0.9),
}

# 身体姿态增量 (z, roll, pitch, yaw)
POSE_BINDINGS = {
    '1': ( 0.02,  0,     0,     0),     # 升高
    '2': (-0.02,  0,     0,     0),     # 降低
    '3': ( 0,     0.05,  0,     0),     # roll 左
    '4': ( 0,    -0.05,  0,     0),     # roll 右
    '5': ( 0,     0,     0.03,  0),     # pitch 前俯
    '6': ( 0,     0,    -0.03,  0),     # pitch 后仰
    '7': ( 0,     0,     0,     0.05),  # yaw 左
    '8': ( 0,     0,     0,    -0.05),  # yaw 右
}

# 姿态限幅
POSE_LIMITS = {
    'z':     (-0.13, 0.10),
    'roll':  (-0.35, 0.35),
    'pitch': (-0.18, 0.18),
    'yaw':   (-0.44, 0.44),
}


class Teleop(Node):
    def __init__(self):
        super().__init__('champ_teleop')

        self.declare_parameter("cmd_vel_topic", "/cmd_vel_teleop")
        self.declare_parameter("body_pose_raw_topic", "body_pose/raw")
        self.declare_parameter("body_pose_topic", "body_pose")
        self.declare_parameter("speed", 0.3)
        self.declare_parameter("turn", 0.5)

        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        body_pose_raw_topic = self.get_parameter("body_pose_raw_topic").value
        body_pose_topic = self.get_parameter("body_pose_topic").value
        self.speed = self.get_parameter("speed").value
        self.turn = self.get_parameter("turn").value

        self.velocity_publisher = self.create_publisher(Twist, cmd_vel_topic, 1)
        self.pose_lite_publisher = self.create_publisher(PoseLite, body_pose_raw_topic, 1)
        self.pose_publisher = self.create_publisher(Pose, body_pose_topic, 1)
        self.joy_subscriber = self.create_subscription(Joy, 'joy', self.joy_callback, 1)

        # Nav2 取消导航（覆盖单点和多点两种 action）
        self.cancel_clients = [
            self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
            self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal'),
        ]

        # CHAMP 步态速度动态调整
        self.gait_param_client = self.create_client(
            SetParameters, '/quadruped_controller_node/set_parameters')

        # 身体姿态状态
        self.pose_z = 0.0
        self.pose_roll = 0.0
        self.pose_pitch = 0.0
        self.pose_yaw = 0.0

        self.poll_keys()

    def joy_callback(self, data):
        twist = Twist()
        twist.linear.x = data.axes[1] * self.speed
        twist.linear.y = data.buttons[4] * data.axes[0] * self.speed
        twist.angular.z = (not data.buttons[4]) * data.axes[0] * self.turn
        self.velocity_publisher.publish(twist)

        body_pose_lite = PoseLite()
        body_pose_lite.roll = (not data.buttons[5]) * -data.axes[3] * 0.349066
        body_pose_lite.pitch = data.axes[4] * 0.174533
        body_pose_lite.yaw = data.buttons[5] * data.axes[3] * 0.436332
        if data.axes[5] < 0:
            body_pose_lite.z = data.axes[5] * 0.5
        self.pose_lite_publisher.publish(body_pose_lite)

        body_pose = Pose()
        body_pose.position.z = body_pose_lite.z
        q = quaternion_from_euler(body_pose_lite.roll, body_pose_lite.pitch, body_pose_lite.yaw)
        body_pose.orientation.w = q[0]
        body_pose.orientation.x = q[1]
        body_pose.orientation.y = q[2]
        body_pose.orientation.z = q[3]
        self.pose_publisher.publish(body_pose)

    def publish_pose(self):
        body_pose_lite = PoseLite()
        body_pose_lite.z = self.pose_z
        body_pose_lite.roll = self.pose_roll
        body_pose_lite.pitch = self.pose_pitch
        body_pose_lite.yaw = self.pose_yaw
        self.pose_lite_publisher.publish(body_pose_lite)

        body_pose = Pose()
        body_pose.position.z = self.pose_z
        q = quaternion_from_euler(self.pose_roll, self.pose_pitch, self.pose_yaw)
        body_pose.orientation.w = q[0]
        body_pose.orientation.x = q[1]
        body_pose.orientation.y = q[2]
        body_pose.orientation.z = q[3]
        self.pose_publisher.publish(body_pose)

    def clamp_pose(self):
        self.pose_z = max(POSE_LIMITS['z'][0], min(POSE_LIMITS['z'][1], self.pose_z))
        self.pose_roll = max(POSE_LIMITS['roll'][0], min(POSE_LIMITS['roll'][1], self.pose_roll))
        self.pose_pitch = max(POSE_LIMITS['pitch'][0], min(POSE_LIMITS['pitch'][1], self.pose_pitch))
        self.pose_yaw = max(POSE_LIMITS['yaw'][0], min(POSE_LIMITS['yaw'][1], self.pose_yaw))

    def sync_gait_speed(self):
        """同步 teleop 速度到 CHAMP 步态控制器上限"""
        if not self.gait_param_client.service_is_ready():
            return
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='gait.max_linear_velocity_x',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=self.speed)),
            Parameter(
                name='gait.max_angular_velocity_z',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=self.turn)),
        ]
        self.gait_param_client.call_async(req)

    def cancel_navigation(self):
        any_ready = False
        req = CancelGoal.Request()
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(req)
                any_ready = True
        # 不管有没有活跃导航，都发零速停车
        self.velocity_publisher.publish(Twist())
        if any_ready:
            print("\033[1;33m⏹ 导航已取消，机器人停止\033[0m")
        else:
            print("\033[1;33m⏹ Nav2 未运行，机器人已停止\033[0m")

    def poll_keys(self):
        self.settings = termios.tcgetattr(sys.stdin)

        try:
            print(HELP_MSG)
            self.sync_gait_speed()
            print(self.format_speed())

            while rclpy.ok():
                key = self.get_key()

                if key in VELOCITY_BINDINGS:
                    vx, vy, vz, wz = VELOCITY_BINDINGS[key]
                    twist = Twist()
                    twist.linear.x = vx * self.speed
                    twist.linear.y = vy * self.speed
                    twist.linear.z = vz * self.speed
                    twist.angular.z = wz * self.turn
                    self.velocity_publisher.publish(twist)

                elif key == 's':
                    # 停止
                    self.velocity_publisher.publish(Twist())

                elif key in SPEED_BINDINGS:
                    sm, tm = SPEED_BINDINGS[key]
                    self.speed *= sm
                    self.turn *= tm
                    self.sync_gait_speed()
                    print(self.format_speed())

                elif key in POSE_BINDINGS:
                    dz, dr, dp, dy = POSE_BINDINGS[key]
                    self.pose_z += dz
                    self.pose_roll += dr
                    self.pose_pitch += dp
                    self.pose_yaw += dy
                    self.clamp_pose()
                    self.publish_pose()
                    print(self.format_pose())

                elif key == 'p':
                    self.cancel_navigation()

                elif key == '0':
                    self.pose_z = 0.0
                    self.pose_roll = 0.0
                    self.pose_pitch = 0.0
                    self.pose_yaw = 0.0
                    self.publish_pose()
                    print("\033[1;33m姿态已归零\033[0m")

                elif key == '\x03':
                    break

                else:
                    # 空闲或未知键时不持续发 0，交由 twist_mux 超时后归还控制权
                    pass

        except Exception as e:
            print(e)
        finally:
            self.velocity_publisher.publish(Twist())
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def format_speed(self):
        return f"\033[1;34m速度: 线速 {self.speed:.2f} m/s | 角速 {self.turn:.2f} rad/s\033[0m"

    def format_pose(self):
        return (f"\033[1;35m姿态: Z={self.pose_z:+.2f} "
                f"roll={math.degrees(self.pose_roll):+.1f}° "
                f"pitch={math.degrees(self.pose_pitch):+.1f}° "
                f"yaw={math.degrees(self.pose_yaw):+.1f}°\033[0m")


if __name__ == "__main__":
    rclpy.init()
    teleop = Teleop()
