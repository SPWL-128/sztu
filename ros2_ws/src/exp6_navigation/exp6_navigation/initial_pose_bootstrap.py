#!/usr/bin/env python3
"""Re-inject the open3d initial pose after the robot has settled.

The spawn pose in ``config/robots.yaml`` is a kinematic prior; the WBC can
rotate the base by a couple of degrees while standing up.  A small yaw error is
enough for indoor ICP (floor-dominated) to settle into a shifted local minimum,
so once the base IMU reports a stable absolute yaw we publish
``<ns>/initialpose`` with the spawn XY / measured base height / *measured* yaw.

This uses the base IMU only -- never Gazebo ground truth.
"""

from __future__ import annotations

import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu

from exp6_common import EventLogger, make_run_id


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class InitialPoseBootstrap(Node):
    def __init__(self) -> None:
        super().__init__("initial_pose_bootstrap")
        self.declare_parameter("imu_topic", "imu/data")
        self.declare_parameter("initial_pose_topic", "initialpose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("spawn_x", 0.0)
        self.declare_parameter("spawn_y", 0.0)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("base_z", 0.0)
        self.declare_parameter("settle_seconds", 8.0)
        self.declare_parameter("stable_seconds", 2.0)
        self.declare_parameter("yaw_std_deg", 0.5)
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("seed", 7)
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.spawn_x = float(self.get_parameter("spawn_x").value)
        self.spawn_y = float(self.get_parameter("spawn_y").value)
        self.spawn_yaw = float(self.get_parameter("spawn_yaw").value)
        self.base_z = float(self.get_parameter("base_z").value)
        self.settle_seconds = float(self.get_parameter("settle_seconds").value)
        self.stable_seconds = float(self.get_parameter("stable_seconds").value)
        self.yaw_std_deg = float(self.get_parameter("yaw_std_deg").value)

        robot_id = self.get_namespace().strip("/").split("/")[-1] or "robot1"
        self.logger = EventLogger(
            run_id=str(self.get_parameter("run_id").value) or make_run_id(),
            robot_id=robot_id,
            node="initial_pose_bootstrap",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
            async_write=True,
        )

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter("initial_pose_topic").value), 10)
        self.create_subscription(
            Imu, str(self.get_parameter("imu_topic").value),
            self._imu_cb, 50)
        self.samples: list[tuple[float, float]] = []
        self.first_sample = None
        self.published = False

    def _imu_cb(self, msg: Imu) -> None:
        if self.published:
            return
        now = self.get_clock().now().nanoseconds * 1.0e-9
        yaw = _yaw(msg.orientation)
        if self.first_sample is None:
            self.first_sample = now
        self.samples.append((now, yaw))
        cutoff = now - self.stable_seconds
        self.samples = [item for item in self.samples if item[0] >= cutoff]
        if now - self.first_sample < self.settle_seconds:
            return
        if len(self.samples) < 10:
            return
        mean = math.atan2(
            sum(math.sin(value) for _, value in self.samples),
            sum(math.cos(value) for _, value in self.samples))
        residuals = [
            math.atan2(math.sin(value - mean), math.cos(value - mean))
            for _, value in self.samples]
        std_deg = math.degrees(math.sqrt(
            sum(value * value for value in residuals) / len(residuals)))
        if std_deg > self.yaw_std_deg:
            return

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = self.spawn_x
        msg.pose.pose.position.y = self.spawn_y
        msg.pose.pose.position.z = self.base_z
        msg.pose.pose.orientation.z = math.sin(mean * 0.5)
        msg.pose.pose.orientation.w = math.cos(mean * 0.5)
        covariance = [0.0] * 36
        covariance[0] = 0.05 ** 2
        covariance[7] = 0.05 ** 2
        covariance[14] = 0.01 ** 2
        covariance[35] = math.radians(2.0) ** 2
        msg.pose.covariance = covariance
        self.publisher.publish(msg)
        self.published = True
        self.logger.event(
            "localization.status", level="INFO", critical=True,
            data={
                "state": "initial_pose_injected",
                "yaw_deg": round(math.degrees(mean), 2),
                "spawn": [self.spawn_x, self.spawn_y],
                "imu_yaw_deg": round(math.degrees(mean), 2),
                "yaw_std_deg": round(std_deg, 3),
                "samples": len(self.samples),
                "source": "spawn_xy+base_imu_yaw",
            })
        self.get_logger().info(
            f"injected initial pose: spawn=({self.spawn_x:.3f},"
            f"{self.spawn_y:.3f},{self.base_z:.3f}) "
            f"yaw={math.degrees(mean):.2f} deg std={std_deg:.2f} deg")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InitialPoseBootstrap()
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
