#!/usr/bin/env python3
"""X11 keyboard teleop with real press/release handling for mapping."""

from __future__ import annotations

import math
import signal
import time
import tkinter as tk

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


LINEAR_SPEED = 0.20
ANGULAR_SPEED = 0.40
PUBLISH_PERIOD_MS = 50
RELEASE_DEBOUNCE_MS = 80
ARM_STEP = 0.003
ARM_SPEED = 0.04


class TeleopGui(Node):
    def __init__(self) -> None:
        super().__init__("go2_piper_teleop_gui")
        self.shutdown_requested = False
        self.closing = False
        self.declare_parameter("enable_arm", False)
        self.enable_arm = bool(self.get_parameter("enable_arm").value)
        self.publisher = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.confirm_publisher = self.create_publisher(Bool, "/go2_piper/pick_confirm", 10)
        self.arm_velocity_publisher = self.create_publisher(
            Twist, "/go2_piper/wbc/ee_velocity_body", 1)
        self.ee_publisher = self.create_publisher(
            PoseStamped, "/go2_piper/wbc/ee_target", 1)
        self.gripper_publisher = self.create_publisher(
            Float64MultiArray, "/go2_piper/gripper/target", 10)
        self.attach_client = self.create_client(Trigger, "/go2_piper/grasp/attach")
        self.detach_client = self.create_client(Trigger, "/go2_piper/grasp/detach")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, "/go2_piper/navigation_pick/state", self.on_state, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.active: set[str] = set()
        self.release_jobs: dict[str, str] = {}
        self.locked = False
        self.was_active = False
        self.nav_state = "READY"
        self.ee_target: PoseStamped | None = None
        self.base_yaw: float | None = None
        self.base_position: tuple[float, float, float] | None = None
        self.base_orientation: tuple[float, float, float, float] | None = None
        self.base_position: tuple[float, float, float] | None = None
        self.base_orientation: tuple[float, float, float, float] | None = None

        self.root = tk.Tk()
        self.root.title("Go2 Piper Navigation Teleop" if self.enable_arm else "Go2 Piper Mapping Teleop")
        self.root.geometry("530x410" if self.enable_arm else "430x260")
        self.root.configure(bg="#151515")
        self.root.protocol("WM_DELETE_WINDOW", self.shutdown)
        self.root.bind("<KeyPress>", self.on_press)
        self.root.bind("<KeyRelease>", self.on_release)
        self.root.focus_force()

        text = (
            "Click this window, then hold keys\n\n"
            "W/S: forward/backward  0.20 m/s\n"
            "A/D: strafe left/right 0.20 m/s\n"
            "Q/E: turn left/right   0.40 rad/s\n"
            "X or Space: stop\n"
            "P: start alignment and grasp after table arrival\n"
            + ("\nI/K: arm forward/backward\n"
               "J/L: arm left/right\n"
               "U/O: arm up/down\n"
               "G: close + attach   F: retry attach   R: open + detach\n" if self.enable_arm else "")
            + "\n"
            "This window uses KeyPress/KeyRelease,\n"
            "so release stops immediately."
        )
        label = tk.Label(
            self.root,
            text=text,
            justify="left",
            fg="#f2f2f2",
            bg="#151515",
            font=("DejaVu Sans Mono", 12),
            padx=18,
            pady=18,
        )
        label.pack(fill="both", expand=True)
        self.status = tk.Label(
            self.root,
            text="cmd: vx=0.00 vy=0.00 wz=0.00",
            fg="#76d275",
            bg="#151515",
            font=("DejaVu Sans Mono", 11),
        )
        self.status.pack(fill="x", pady=(0, 12))
        self.root.after(PUBLISH_PERIOD_MS, self.tick)

    def on_press(self, event) -> None:
        key = event.keysym.lower()
        char = (event.char or "").lower()
        key = char if char in {"w", "a", "s", "d", "q", "e", "x", "p",
                               "i", "k", "j", "l", "u", "o", "g", "f", "r"} else key
        if key == "p":
            if self.nav_state.startswith("WAITING_FOR_PICK_CONFIRM"):
                self.confirm_publisher.publish(Bool(data=True))
            return
        if self.locked:
            return
        if self.enable_arm and key in {"i", "k", "j", "l", "u", "o"}:
            # X11 key auto-repeat is delivered as Release/Press pairs.  Cancel
            # the pending release so holding a key remains continuous.
            if key in self.release_jobs:
                self.root.after_cancel(self.release_jobs.pop(key))
            self.active.add(key)
            return
        if self.enable_arm and key == "g":
            self.gripper_publisher.publish(Float64MultiArray(data=[0.004, -0.004]))
            self.root.after(1000, lambda: self.call_trigger(self.attach_client))
            return
        if self.enable_arm and key == "f":
            self.call_trigger(self.attach_client)
            return
        if self.enable_arm and key == "r":
            self.call_trigger(self.detach_client)
            self.gripper_publisher.publish(Float64MultiArray(data=[0.04, -0.04]))
            return
        if key in self.release_jobs:
            self.root.after_cancel(self.release_jobs.pop(key))
        if key in {"space", "x"}:
            self.active.clear()
            self.publish_stop()
            return
        if key in {"w", "a", "s", "d", "q", "e"}:
            # Do not pin the gripper in odom while the base is moving.
            self.ee_target = None
            self.active.add(key)

    def on_release(self, event) -> None:
        key = event.keysym.lower()
        char = (event.char or "").lower()
        key = char if char in {"w", "a", "s", "d", "q", "e", "x",
                               "i", "k", "j", "l", "u", "o"} else key
        motion_keys = {"w", "a", "s", "d", "q", "e"}
        arm_keys = {"i", "k", "j", "l", "u", "o"}
        if key in arm_keys:
            if key in self.release_jobs:
                self.root.after_cancel(self.release_jobs.pop(key))
            # A following auto-repeat KeyPress cancels this job.  A physical
            # release has no following press, so it stops after the debounce.
            self.release_jobs[key] = self.root.after(
                RELEASE_DEBOUNCE_MS,
                lambda key=key: self.finish_arm_release(key))
            return
        if key in motion_keys:
            if key in self.release_jobs:
                self.root.after_cancel(self.release_jobs.pop(key))
            self.release_jobs[key] = self.root.after(
                RELEASE_DEBOUNCE_MS,
                lambda key=key: self.finish_release(key))

    def finish_release(self, key: str, arm_key: bool = False) -> None:
        self.release_jobs.pop(key, None)
        self.active.discard(key)
        if arm_key and not any(k in self.active for k in {"i", "k", "j", "l", "u", "o"}):
            self.hold_current_arm_pose()

    def finish_arm_release(self, key: str) -> None:
        self.release_jobs.pop(key, None)
        self.active.discard(key)
        if not any(k in self.active for k in {"i", "k", "j", "l", "u", "o"}):
            self.arm_velocity_publisher.publish(Twist())
            self.ee_target = None

    def command(self) -> tuple[float, float, float]:
        if self.locked:
            return 0.0, 0.0, 0.0
        vx = 0.0
        vy = 0.0
        wz = 0.0
        if "w" in self.active:
            vx += LINEAR_SPEED
        if "s" in self.active:
            vx -= LINEAR_SPEED
        if "a" in self.active:
            vy += LINEAR_SPEED
        if "d" in self.active:
            vy -= LINEAR_SPEED
        if "q" in self.active:
            wz += ANGULAR_SPEED
        if "e" in self.active:
            wz -= ANGULAR_SPEED
        return vx, vy, wz

    def move_arm(self, key: str) -> None:
        # Build every command from the measured TCP pose, not from an
        # accumulated target.  The target therefore stays one small control
        # step ahead and cannot keep running after the key is released.
        target = self.measured_ee_target()
        if target is None:
            return
        self.ee_target = target
        delta_body = {
            "i": (ARM_STEP, 0.0, 0.0), "k": (-ARM_STEP, 0.0, 0.0),
            "j": (0.0, ARM_STEP, 0.0), "l": (0.0, -ARM_STEP, 0.0),
            "u": (0.0, 0.0, ARM_STEP), "o": (0.0, 0.0, -ARM_STEP),
        }[key]
        # Use the actual Gazebo/WBC odometry yaw instead of the navigation TF
        # tree, whose body/base sensor transforms include mounting rotations.
        if self.base_yaw is None:
            self.get_logger().warning("base odometry unavailable")
            return
        yaw = self.base_yaw
        c, s = math.cos(yaw), math.sin(yaw)
        dx = c * delta_body[0] - s * delta_body[1]
        dy = s * delta_body[0] + c * delta_body[1]
        self.ee_target.pose.position.x += dx
        self.ee_target.pose.position.y += dy
        self.ee_target.pose.position.z += delta_body[2]

    def hold_current_arm_pose(self) -> None:
        self.ee_target = self.measured_ee_target()

    def measured_ee_target(self) -> PoseStamped | None:
        if self.base_position is None or self.base_orientation is None:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                "base", "end_effector", rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warning(f"local arm TF unavailable: {exc}")
            return None
        local = transform.transform.translation
        local_q = transform.transform.rotation
        qx, qy, qz, qw = self.base_orientation
        # Rotate the local TCP translation by the measured base quaternion.
        tx = 2.0 * (qy * local.z - qz * local.y)
        ty = 2.0 * (qz * local.x - qx * local.z)
        tz = 2.0 * (qx * local.y - qy * local.x)
        rx = local.x + qw * tx + (qy * tz - qz * ty)
        ry = local.y + qw * ty + (qz * tx - qx * tz)
        rz = local.z + qw * tz + (qx * ty - qy * tx)
        target = PoseStamped()
        target.header.frame_id = "odom"
        target.pose.position.x = self.base_position[0] + rx
        target.pose.position.y = self.base_position[1] + ry
        target.pose.position.z = self.base_position[2] + rz
        # Preserve the measured tool orientation.  WBC expects a world
        # quaternion, so compose base-world and tool-base orientations.
        lx, ly, lz, lw = local_q.x, local_q.y, local_q.z, local_q.w
        target.pose.orientation.x = qw * lx + qx * lw + qy * lz - qz * ly
        target.pose.orientation.y = qw * ly - qx * lz + qy * lw + qz * lx
        target.pose.orientation.z = qw * lz + qx * ly - qy * lx + qz * lw
        target.pose.orientation.w = qw * lw - qx * lx - qy * ly - qz * lz
        return target

    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.base_position = (p.x, p.y, p.z)
        self.base_orientation = (q.x, q.y, q.z, q.w)
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.base_yaw = math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def call_trigger(client) -> None:
        if client.service_is_ready():
            client.call_async(Trigger.Request())

    def tick(self) -> None:
        if self.shutdown_requested:
            self.shutdown()
            return
        rclpy.spin_once(self, timeout_sec=0.0)
        vx, vy, wz = self.command()
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        moving = bool(self.active) and not self.locked
        if moving:
            self.publisher.publish(msg)
        elif self.was_active:
            self.publisher.publish(Twist())
        if not self.locked:
            arm_keys = {"i", "k", "j", "l", "u", "o"}
            # Do not publish idle zero commands.  A zero command is sent once
            # by finish_arm_release(); publishing it continuously would make
            # WBC enter manual IK mode before the operator touches the arm.
            if any(key in self.active for key in arm_keys):
                arm_cmd = Twist()
                arm_cmd.linear.x = ARM_SPEED * (
                    float("i" in self.active) - float("k" in self.active))
                arm_cmd.linear.y = ARM_SPEED * (
                    float("j" in self.active) - float("l" in self.active))
                arm_cmd.linear.z = ARM_SPEED * (
                    float("u" in self.active) - float("o" in self.active))
                self.arm_velocity_publisher.publish(arm_cmd)
        self.was_active = moving
        mode = "LOCKED BY GRASP" if self.locked else self.nav_state
        self.status.configure(text=f"{mode} | cmd: vx={vx:.2f} vy={vy:.2f} wz={wz:.2f}")
        self.root.after(PUBLISH_PERIOD_MS, self.tick)

    def on_state(self, msg: String) -> None:
        self.nav_state = msg.data
        lock = msg.data.startswith("PICK:") or msg.data.startswith("PICK_STARTING")
        # Never hold a manual world-frame arm target while Nav2 moves the base.
        if "NAVIGAT" in msg.data.upper():
            self.ee_target = None
            self.active.difference_update({"i", "k", "j", "l", "u", "o"})
            self.arm_velocity_publisher.publish(Twist())
        if lock and not self.locked:
            self.active.clear()
            self.ee_target = None
            self.arm_velocity_publisher.publish(Twist())
            self.publish_stop()
        self.locked = lock

    def publish_stop(self) -> None:
        self.publisher.publish(Twist())

    def shutdown(self) -> None:
        if self.closing:
            return
        self.closing = True
        self.active.clear()
        self.publish_stop()
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main(args=None) -> int:
    # Let Tk's main thread stop publishing before destroying the ROS context.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TeleopGui()
    def request_shutdown(signum, frame):
        node.shutdown_requested = True
    previous = {sig: signal.signal(sig, request_shutdown)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        node.run()
    finally:
        node.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
