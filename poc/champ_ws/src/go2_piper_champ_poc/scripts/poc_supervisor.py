#!/usr/bin/env python3
"""PoC supervisor: load controllers while paused, then activate and unpause.

Controller activation needs controller-manager update cycles, which do not
exist while Gazebo is paused.  The launch therefore loads/configure the
controllers with ``spawner --stopped``; this node waits for that, publishes the
arm hold, requests activation and unpauses physics in the same step, then
announces ``/poc/ready`` after a short settling period.
"""

from __future__ import annotations

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Empty


class PocSupervisor(Node):
    def __init__(self) -> None:
        super().__init__("poc_supervisor")
        self.declare_parameter("controller_manager", "/controller_manager")
        self.declare_parameter("controllers", [
            "joint_state_broadcaster",
            "leg_joint_trajectory_controller",
            "arm_position_controller",
            "gripper_effort_controller",
        ])
        self.declare_parameter("arm_topic", "/arm_position_controller/commands")
        self.declare_parameter("arm_positions", [0.0] * 6)
        self.declare_parameter("gripper_topic", "/gripper_effort_controller/commands")
        self.declare_parameter("gripper_commands", [0.0, 0.0])
        self.declare_parameter("unpause_service", "/unpause_physics")
        self.declare_parameter("ready_topic", "/poc/ready")
        self.declare_parameter("settle_sim_seconds", 3.0)
        self.declare_parameter("poll_period_s", 0.5)
        self.declare_parameter("load_timeout_s", 300.0)

        manager = str(self.get_parameter("controller_manager").value).rstrip("/")
        self.expected = list(self.get_parameter("controllers").value)
        self.settle_sim_seconds = float(
            self.get_parameter("settle_sim_seconds").value)
        self.poll_period = float(self.get_parameter("poll_period_s").value)
        self.load_timeout_s = float(self.get_parameter("load_timeout_s").value)

        self.arm_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("arm_topic").value), 10)
        self.gripper_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("gripper_topic").value), 10)
        self.ready_pub = self.create_publisher(
            Bool, str(self.get_parameter("ready_topic").value), 10)

        self.arm_msg = Float64MultiArray()
        self.arm_msg.data = [
            float(v) for v in self.get_parameter("arm_positions").value]
        self.gripper_msg = Float64MultiArray()
        self.gripper_msg.data = [
            float(v) for v in self.get_parameter("gripper_commands").value]

        self.list_client = self.create_client(
            ListControllers, f"{manager}/list_controllers")
        self.switch_client = self.create_client(
            SwitchController, f"{manager}/switch_controller")
        self.unpause_client = self.create_client(
            Empty, str(self.get_parameter("unpause_service").value))
        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_sub = self.create_subscription(
            Clock, "/clock", self._clock_cb, clock_qos)

        self.latest_sim_time = None
        self.unpause_started_at = None
        self.ready = False
        self.controllers_loaded = False
        self.switch_requested = False
        self.switch_ok = False
        self.load_started_at = self.get_clock().now()
        self.pending_list = None
        self.pending_switch = None
        self.pending_unpause = None
        self.create_timer(self.poll_period, self._poll)
        self.create_timer(0.5, self._publish_holds)
        self.create_timer(0.1, self._check_settle)
        self.get_logger().info(
            "waiting for controllers to be loaded: " + ", ".join(self.expected))

    def _clock_cb(self, msg: Clock) -> None:
        self.latest_sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _publish_holds(self) -> None:
        self.arm_pub.publish(self.arm_msg)
        self.gripper_pub.publish(self.gripper_msg)
        if self.ready:
            self.ready_pub.publish(Bool(data=True))

    def _poll(self) -> None:
        if self.ready:
            return
        elapsed = (self.get_clock().now() - self.load_started_at).nanoseconds / 1e9
        if not self.controllers_loaded and elapsed > self.load_timeout_s:
            self.get_logger().error(
                f"controllers not loaded after {self.load_timeout_s:.0f} s")
            return
        if not self.list_client.service_is_ready():
            return
        if self.pending_list is not None and not self.pending_list.done():
            return
        self.pending_list = self.list_client.call_async(ListControllers.Request())
        self.pending_list.add_done_callback(self._list_cb)

    def _list_cb(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - surface service failures
            self.get_logger().warn(f"list_controllers failed: {exc}")
            return
        states = {c.name: c.state for c in response.controller}
        missing = [name for name in self.expected if name not in states]
        if missing:
            self.get_logger().info(
                "controllers not loaded yet: " + ", ".join(missing))
            return
        if not self.controllers_loaded:
            self.controllers_loaded = True
            self._publish_holds()
            self.get_logger().info(
                "controllers loaded: " + ", ".join(
                    f"{name}={states[name]}" for name in self.expected))
        if all(states[name] == "active" for name in self.expected):
            if self.unpause_started_at is None:
                self.unpause_started_at = self.latest_sim_time
            return
        if self.switch_requested:
            return
        self._publish_holds()
        request = SwitchController.Request()
        request.activate_controllers = self.expected
        request.deactivate_controllers = []
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 30
        request.timeout.nanosec = 0
        self.switch_requested = True
        self.get_logger().info("requesting controller activation and unpausing")
        self.pending_switch = self.switch_client.call_async(request)
        self.pending_switch.add_done_callback(self._switch_cb)
        self.pending_unpause = self.unpause_client.call_async(Empty.Request())
        self.pending_unpause.add_done_callback(self._unpaused_cb)

    def _switch_cb(self, future) -> None:
        try:
            self.switch_ok = bool(future.result().ok)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"switch_controller failed: {exc}")
            return
        self.get_logger().info(f"switch_controller ok={self.switch_ok}")

    def _unpaused_cb(self, future) -> None:
        try:
            future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"unpause failed: {exc}")
            return
        self.get_logger().info("physics unpaused")

    def _check_settle(self) -> None:
        if self.ready or not self.switch_ok:
            return
        if self.unpause_started_at is None:
            if self.latest_sim_time is not None:
                self.unpause_started_at = self.latest_sim_time
            return
        if self.latest_sim_time is None:
            return
        if self.latest_sim_time - self.unpause_started_at < self.settle_sim_seconds:
            return
        self.ready = True
        self.ready_pub.publish(Bool(data=True))
        self.get_logger().info("PoC ready")


def main() -> int:
    rclpy.init()
    node = PocSupervisor()
    try:
        while rclpy.ok() and not node.ready:
            rclpy.spin_once(node, timeout_sec=0.1)
        node._publish_holds()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
