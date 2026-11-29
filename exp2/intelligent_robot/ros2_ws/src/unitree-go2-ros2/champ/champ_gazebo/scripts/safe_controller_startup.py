#!/usr/bin/env python3

"""Activate Gazebo controllers safely before releasing continuous physics."""

import argparse
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Empty


def _as_bool(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def _remaining(deadline):
    return max(0.0, deadline - time.monotonic())


def _wait_for_service(client, deadline):
    while rclpy.ok() and _remaining(deadline) > 0.0:
        if client.wait_for_service(timeout_sec=min(0.5, _remaining(deadline))):
            return True
    return False


def _spin_until_done(node, future, deadline, slice_seconds=0.1):
    while rclpy.ok() and not future.done() and _remaining(deadline) > 0.0:
        rclpy.spin_once(node, timeout_sec=min(slice_seconds, _remaining(deadline)))
    return future.done()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--controllers", nargs="+", required=True)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--step-iterations", type=int, default=10)
    parser.add_argument("--poll-period", type=float, default=0.25)
    parser.add_argument("--keep-paused", default="false")
    args = parser.parse_args(remove_ros_args()[1:])

    timeout = max(1.0, args.timeout)
    deadline = time.monotonic() + timeout
    manager = args.controller_manager.rstrip("/")

    rclpy.init()
    node = Node("go2_safe_controller_startup")
    switch_client = node.create_client(
        SwitchController, f"{manager}/switch_controller")
    list_client = node.create_client(
        ListControllers, f"{manager}/list_controllers")
    unpause_client = node.create_client(Empty, "/unpause_physics")

    try:
        if not _wait_for_service(switch_client, deadline):
            node.get_logger().error(
                "Controller switch service did not become available; "
                "Gazebo remains paused.")
            return 1

        request = SwitchController.Request()
        request.activate_controllers = args.controllers
        request.deactivate_controllers = []
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = int(timeout)
        request.timeout.nanosec = int((timeout - int(timeout)) * 1e9)
        switch_future = switch_client.call_async(request)

        # gazebo_ros2_control applies lifecycle switches from its simulation
        # update callback. Advance only small, bounded bursts while the world
        # is paused. Once the switch response arrives, no more step command is
        # issued, so a delayed command cannot pause Gazebo again later.
        while rclpy.ok() and not switch_future.done() and _remaining(deadline) > 0.0:
            try:
                subprocess.run(
                    ["gz", "world", "-m", str(max(1, args.step_iterations))],
                    check=True,
                    timeout=min(5.0, max(0.5, _remaining(deadline))),
                )
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                node.get_logger().warning(f"Gazebo step command failed: {exc}")
            rclpy.spin_once(node, timeout_sec=0.0)
            if not switch_future.done():
                time.sleep(max(0.01, args.poll_period))

        if not switch_future.done() or not switch_future.result().ok:
            node.get_logger().error(
                "Controller activation failed or timed out; Gazebo remains "
                "paused to prevent the robot from collapsing.")
            return 1

        if not _wait_for_service(list_client, deadline):
            node.get_logger().error(
                "Could not verify controller states; Gazebo remains paused.")
            return 1

        list_future = list_client.call_async(ListControllers.Request())
        if not _spin_until_done(node, list_future, deadline):
            node.get_logger().error(
                "Controller state verification timed out; Gazebo remains paused.")
            return 1

        states = {item.name: item.state for item in list_future.result().controller}
        inactive = [name for name in args.controllers if states.get(name) != "active"]
        if inactive:
            node.get_logger().error(
                f"Controllers are not active: {inactive}; Gazebo remains paused.")
            return 1

        if _as_bool(args.keep_paused):
            node.get_logger().info(
                "All controllers are active; Gazebo remains paused by request.")
            return 0

        if not _wait_for_service(unpause_client, deadline):
            node.get_logger().error(
                "Gazebo unpause service did not become available; world remains paused.")
            return 1

        unpause_future = unpause_client.call_async(Empty.Request())
        if not _spin_until_done(node, unpause_future, deadline):
            node.get_logger().error("Gazebo unpause request timed out.")
            return 1

        node.get_logger().info(
            "All controllers are active; Gazebo physics is running continuously.")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
