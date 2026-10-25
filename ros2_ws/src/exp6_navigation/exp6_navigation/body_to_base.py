#!/usr/bin/env python3
"""Publish the static FAST-LIO body -> robot base transform.

FAST-LIO publishes camera_init -> body where body is the MID-360 built-in IMU
frame.  The robot model publishes base -> ... -> livox_imu_frame.  open3d_loc
needs body -> base to convert its /Odometry input to the base frame.  The
transform is derived from the URDF TF at runtime instead of being hard-coded.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def _quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _quat_conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def _rotate(q, v):
    qv = (v[0], v[1], v[2], 0.0)
    return _quat_multiply(_quat_multiply(q, qv), _quat_conjugate(q))[:3]


class BodyToBase(Node):
    def __init__(self) -> None:
        super().__init__("body_to_base")
        self.declare_parameter("frame_prefix", "")
        self.declare_parameter("base_frame", "base")
        self.declare_parameter("body_frame", "body")
        self.declare_parameter("imu_frame", "livox_imu_frame")
        self.declare_parameter("lookup_period_s", 0.5)

        prefix = str(self.get_parameter("frame_prefix").value)
        self.base_frame = prefix + str(self.get_parameter("base_frame").value)
        self.body_frame = prefix + str(self.get_parameter("body_frame").value)
        self.imu_frame = prefix + str(self.get_parameter("imu_frame").value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.published = False
        self.last_warning = 0.0
        self.create_timer(
            float(self.get_parameter("lookup_period_s").value), self._try_publish)

    def _try_publish(self) -> None:
        if self.published:
            return
        try:
            transform = self.buffer.lookup_transform(
                self.base_frame, self.imu_frame, Time())
        except Exception as exc:  # tf2 raises several lookup exceptions
            now = self.get_clock().now().nanoseconds * 1.0e-9
            if now - self.last_warning > 5.0:
                self.last_warning = now
                self.get_logger().warning(
                    f"waiting for TF {self.base_frame} -> {self.imu_frame}: {exc}")
            return

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        q_base_imu = (rotation.x, rotation.y, rotation.z, rotation.w)
        q_imu_base = _quat_conjugate(q_base_imu)
        t_imu_base = _rotate(
            q_imu_base, (-translation.x, -translation.y, -translation.z))

        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.body_frame
        msg.child_frame_id = self.base_frame
        msg.transform.translation.x = float(t_imu_base[0])
        msg.transform.translation.y = float(t_imu_base[1])
        msg.transform.translation.z = float(t_imu_base[2])
        msg.transform.rotation.x = float(q_imu_base[0])
        msg.transform.rotation.y = float(q_imu_base[1])
        msg.transform.rotation.z = float(q_imu_base[2])
        msg.transform.rotation.w = float(q_imu_base[3])
        self.broadcaster.sendTransform(msg)
        self.published = True
        self.get_logger().info(
            "published static TF "
            f"{self.body_frame} -> {self.base_frame} "
            f"(xyz={t_imu_base[0]:.4f},{t_imu_base[1]:.4f},{t_imu_base[2]:.4f})")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BodyToBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
