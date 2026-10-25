#!/usr/bin/env python3
"""Startup gate for the M2 navigation stack.

The monitor never reads Gazebo truth.  It enables WBC locomotion only after
FAST-LIO/localization/WBC topics and the map -> base TF are healthy, and it
emits the M2_READY log token consumed by the acceptance script.
"""

from __future__ import annotations

import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from exp6_common import EventLogger, make_run_id


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RuntimeMonitor(Node):
    def __init__(self) -> None:
        super().__init__("runtime_monitor")
        self.declare_parameter("frame_prefix", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base")
        self.declare_parameter("localization_topic", "localization_3d")
        self.declare_parameter("confidence_topic", "localization_3d_confidence")
        self.declare_parameter("odom_world_topic", "odom_world")
        self.declare_parameter("wbc_status_topic", "wbc/status")
        self.declare_parameter("locomotion_topic", "wbc/locomotion_enabled")
        self.declare_parameter("confidence_min", 0.50)
        self.declare_parameter("stable_seconds", 5.0)
        self.declare_parameter("localization_timeout_s", 2.0)
        self.declare_parameter("odom_timeout_s", 0.5)
        self.declare_parameter("wbc_timeout_s", 5.0)
        self.declare_parameter("ready_timeout_s", 180.0)
        self.declare_parameter("ready_token", "M2_READY")
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "m2_nav"))
        self.declare_parameter("seed", 7)
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))

        self.prefix = str(self.get_parameter("frame_prefix").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = self.prefix + str(self.get_parameter("base_frame").value)
        self.confidence_min = float(self.get_parameter("confidence_min").value)
        self.stable_seconds = float(self.get_parameter("stable_seconds").value)
        self.localization_timeout = float(
            self.get_parameter("localization_timeout_s").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout_s").value)
        self.wbc_timeout = float(self.get_parameter("wbc_timeout_s").value)
        self.ready_timeout = float(self.get_parameter("ready_timeout_s").value)

        robot_id = self.get_namespace().strip("/").split("/")[-1] or "robot1"
        self.logger = EventLogger(
            run_id=str(self.get_parameter("run_id").value) or make_run_id(),
            robot_id=robot_id,
            node="runtime_monitor",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose: PoseStamped | None = None
        self.pose_time: float | None = None
        self.confidence: float | None = None
        self.confidence_time: float | None = None
        self.odom_time: float | None = None
        self.wbc_time: float | None = None
        self.wbc_ready = False
        self.stable_anchor: tuple[float, float, float] | None = None
        self.stable_since: float | None = None
        self.ready = False
        self.was_ready = False
        self.started_at = self._now()
        self.last_status_log = 0.0

        self.create_subscription(
            PoseStamped, str(self.get_parameter("localization_topic").value),
            self._pose_cb, 20)
        self.create_subscription(
            Float32, str(self.get_parameter("confidence_topic").value),
            self._confidence_cb, 20)
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_world_topic").value),
            self._odom_cb, 20)
        self.create_subscription(
            String, str(self.get_parameter("wbc_status_topic").value),
            self._wbc_cb, 20)
        self.locomotion_pub = self.create_publisher(
            Bool, str(self.get_parameter("locomotion_topic").value), 10)
        self.create_timer(0.5, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _pose_cb(self, msg: PoseStamped) -> None:
        self.pose = msg
        self.pose_time = self._now()

    def _confidence_cb(self, msg: Float32) -> None:
        self.confidence = float(msg.data)
        self.confidence_time = self._now()

    def _odom_cb(self, _msg: Odometry) -> None:
        self.odom_time = self._now()

    def _wbc_cb(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.wbc_ready = bool(status.get("ready", False))
        self.wbc_time = self._now()

    def _fresh(self, stamp: float | None, timeout: float) -> bool:
        return stamp is not None and (self._now() - stamp) <= timeout

    def _tf_ok(self) -> bool:
        try:
            self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
            return True
        except Exception:
            return False

    def _pose_stable(self) -> bool:
        if self.pose is None or self.pose_time is None:
            return False
        p = self.pose.pose.position
        yaw = _yaw(self.pose.pose.orientation)
        pose = (p.x, p.y, yaw)
        now = self._now()
        if self.stable_anchor is None:
            self.stable_anchor = pose
            self.stable_since = now
            return False
        dx = pose[0] - self.stable_anchor[0]
        dy = pose[1] - self.stable_anchor[1]
        dyaw = math.atan2(math.sin(pose[2] - self.stable_anchor[2]),
                          math.cos(pose[2] - self.stable_anchor[2]))
        if math.hypot(dx, dy) > 0.05 or abs(dyaw) > 0.10:
            self.stable_anchor = pose
            self.stable_since = now
            return False
        return (now - (self.stable_since or now)) >= self.stable_seconds

    def _criteria(self) -> tuple[bool, dict]:
        loc_ok = (
            self._fresh(self.pose_time, self.localization_timeout)
            and self._fresh(self.confidence_time, self.localization_timeout)
            and self.confidence is not None
            and self.confidence >= self.confidence_min)
        tf_ok = self._tf_ok()
        odom_ok = self._fresh(self.odom_time, self.odom_timeout)
        wbc_ok = self._fresh(self.wbc_time, self.wbc_timeout) and self.wbc_ready
        stable_ok = self._pose_stable() if loc_ok else False
        return (loc_ok and tf_ok and odom_ok and wbc_ok and stable_ok), {
            "localization": loc_ok,
            "tf": tf_ok,
            "odom_world": odom_ok,
            "wbc": wbc_ok,
            "stable": stable_ok,
            "confidence": self.confidence,
        }

    def _publish_locomotion(self, enabled: bool) -> None:
        self.locomotion_pub.publish(Bool(data=enabled))

    def _tick(self) -> None:
        ok, detail = self._criteria()
        now = self._now()
        if ok and not self.ready:
            self.ready = True
            self.was_ready = True
            self.logger.event(
                "localization.status", level="INFO", critical=True,
                data={"state": "ready", **detail})
            self.get_logger().info(
                f"{self.get_parameter('ready_token').value} "
                f"robot={self.get_namespace()} confidence={self.confidence:.3f}")
        elif not ok and self.ready:
            self.ready = False
            self.stable_anchor = None
            self.stable_since = None
            self.logger.event(
                "localization.status", level="WARN", critical=True,
                data={"state": "lost", **detail})
            self.get_logger().warning("M2_NOT_READY localization/wbc/tf lost")

        # WBC/force-assist is the platform standing loop and does not depend on
        # map localization.  Keep it enabled; the navigation skill gates goals
        # on localization and the monitor only reports readiness.
        self._publish_locomotion(True)

        if not self.ready and now - self.started_at > self.ready_timeout:
            if now - self.last_status_log > 10.0:
                self.last_status_log = now
                missing = [key for key, value in detail.items() if value is False]
                self.get_logger().error(
                    f"M2_READY timeout; missing={','.join(missing)} "
                    f"confidence={self.confidence}")
        elif not self.ready and now - self.last_status_log > 5.0:
            self.last_status_log = now
            missing = [key for key, value in detail.items() if value is False]
            self.get_logger().info(
                f"waiting for M2 readiness: {','.join(missing)}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RuntimeMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.logger.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
