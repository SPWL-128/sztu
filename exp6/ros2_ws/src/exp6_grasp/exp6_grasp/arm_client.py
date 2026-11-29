"""Small ViperX arm client: joint-state feedback + streamed position targets."""

from __future__ import annotations

import math
import threading
import time

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM_JOINTS = ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate")
ARM_COMMAND_JOINTS = ARM_JOINTS + ("gripper",)
FINGER_JOINTS = ("left_finger", "right_finger")
ALL_JOINTS = ARM_COMMAND_JOINTS + FINGER_JOINTS


class ArmClient:
    def __init__(self, node, robot_id: str, callback_group=None,
                 rate_hz: float = 50.0):
        self.node = node
        self.robot_id = robot_id
        self.rate_hz = max(10.0, float(rate_hz))
        self._lock = threading.Lock()
        self._positions: dict[str, float] = {}
        self._stamp = 0.0
        self.arm_pub = node.create_publisher(
            Float64MultiArray,
            f"/{robot_id}/arm_position_controller/commands", 10)
        self.gripper_pub = node.create_publisher(
            Float64MultiArray,
            f"/{robot_id}/gripper_position_controller/commands", 10)
        node.create_subscription(
            JointState, f"/{robot_id}/joint_states", self._on_joint_state, 50,
            callback_group=callback_group)

    def _on_joint_state(self, message: JointState) -> None:
        with self._lock:
            for name, position in zip(message.name, message.position):
                if name in ALL_JOINTS:
                    self._positions[name] = float(position)
            self._stamp = time.monotonic()

    def positions(self) -> dict[str, float] | None:
        with self._lock:
            if not all(name in self._positions for name in ALL_JOINTS):
                return None
            return {name: self._positions[name] for name in ALL_JOINTS}

    def arm_positions(self) -> list[float] | None:
        values = self.positions()
        if values is None:
            return None
        return [values[name] for name in ARM_JOINTS]

    def arm6_positions(self) -> list[float] | None:
        values = self.positions()
        if values is None:
            return None
        return [values[name] for name in ARM_COMMAND_JOINTS]

    def finger_positions(self) -> list[float] | None:
        values = self.positions()
        if values is None:
            return None
        return [values["left_finger"], values["right_finger"]]

    def wait_ready(self, timeout_s: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.positions() is not None:
                return True
            time.sleep(0.05)
        return False

    def command(self, arm, gripper) -> None:
        arm_message = Float64MultiArray()
        arm_message.data = [float(value) for value in arm]
        self.arm_pub.publish(arm_message)
        gripper_message = Float64MultiArray()
        gripper_message.data = [float(value) for value in gripper]
        self.gripper_pub.publish(gripper_message)

    def command_gripper(self, gripper) -> None:
        message = Float64MultiArray()
        message.data = [float(value) for value in gripper]
        self.gripper_pub.publish(message)

    def _publish_for(self, arm, gripper, duration_s: float) -> None:
        deadline = time.monotonic() + max(0.0, duration_s)
        period = 1.0 / self.rate_hz
        while time.monotonic() < deadline:
            self.command(arm, gripper)
            time.sleep(period)
        self.command(arm, gripper)

    def move_joints(self, target_arm, target_gripper, duration_s: float,
                    timeout_s: float = 8.0, tolerance: float = 0.08,
                    cancel_check=None) -> tuple[bool, str]:
        current = self.arm6_positions()
        if current is None:
            return False, "arm joint states unavailable"
        start = list(current)
        target = [float(value) for value in target_arm]
        if len(target) != 6:
            return False, "arm command needs 6 joints"
        delta = max(abs(a - b) for a, b in zip(start, target))
        period = 1.0 / self.rate_hz
        move_s = max(float(duration_s), delta / 0.6, 0.2)
        steps = max(1, int(move_s / period))
        for step in range(steps + 1):
            if cancel_check is not None and cancel_check():
                return False, "canceled"
            frac = step / steps
            arm = [a + (b - a) * frac for a, b in zip(start, target)]
            self.command(arm, target_gripper)
            time.sleep(period)
        deadline = time.monotonic() + timeout_s
        settle = 0
        while time.monotonic() < deadline:
            if cancel_check is not None and cancel_check():
                return False, "canceled"
            actual = self.arm6_positions()
            if actual is not None:
                error = max(abs(a - b) for a, b in zip(actual, target))
                settle = settle + 1 if error <= tolerance else 0
                if settle >= 3:
                    return True, ""
            self.command(target_arm, target_gripper)
            time.sleep(period)
        return False, "joint target timeout"

    def move_tool_path(self, points, pitch: float, gripper_yaw: float,
                       tool_offset: float, yaw_offset: float,
                       target_gripper, step_duration: float = 0.18,
                       seed=None, cancel_check=None,
                       solver=None) -> tuple[bool, str]:
        """Move the tool through Cartesian points (5 mm steps recommended)."""
        if solver is None:
            from .kinematics import inverse as solver
        joints = []
        seed_joints = list(seed) if seed is not None else self.arm_positions()
        for point in points:
            q = solver(point, pitch, gripper_yaw, tool_offset=tool_offset,
                       yaw_offset=yaw_offset, seed=seed_joints)
            if q is None:
                return False, f"IK unreachable at {point}"
            joints.append(q)
            seed_joints = q
        for q in joints:
            ok, reason = self.move_joints(
                list(q) + [0.0], target_gripper, step_duration, timeout_s=8.0,
                cancel_check=cancel_check)
            if not ok:
                return False, reason
        return True, ""

    def set_gripper(self, gripper, wait_s: float = 0.6) -> None:
        deadline = time.monotonic() + max(0.0, wait_s)
        period = 1.0 / self.rate_hz
        while time.monotonic() < deadline:
            self.command_gripper(gripper)
            time.sleep(period)
        self.command_gripper(gripper)

    def hold(self, arm, gripper) -> None:
        self.command(arm, gripper)

    @staticmethod
    def interpolate_line(start, end, step: float = 0.005):
        distance = math.dist(start, end)
        count = max(1, int(math.ceil(distance / max(step, 1e-4))))
        return [
            tuple(start[i] + (end[i] - start[i]) * (index / count)
                  for i in range(3))
            for index in range(count + 1)
        ]
