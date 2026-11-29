#!/usr/bin/env python3
"""Acceptance-only entity state snapshot with an optional sim-time interval.

This tool reads Gazebo entity state and controller_manager state.  It is not a
control input and must never be imported by runtime nodes.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.srv import GetEntityState
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml


def expected_entities(layout_path: Path, robots_path: Path,
                      bringup_path: Path) -> list[str]:
    layout = yaml.safe_load(layout_path.read_text(encoding="utf-8"))
    robots = yaml.safe_load(robots_path.read_text(encoding="utf-8"))["robots"]
    bringup = yaml.safe_load(bringup_path.read_text(encoding="utf-8"))["m1"]
    names = ["Buliding"]
    floor_collision = bringup.get("floor_collision") or {}
    if floor_collision.get("enabled", False):
        names.extend(f"floor_collision_{floor['id'].lower()}"
                     for floor in layout.get("floors") or [])
    for floor in layout.get("floors") or []:
        names.append(floor["bin"]["id"])
        for table in floor.get("tables") or []:
            names.append(table["id"])
            names.extend(cube["id"] for cube in table.get("cubes") or [])
    names.extend(robot["entity"] for robot in robots)
    return names


class Snapshot(Node):
    def __init__(self) -> None:
        super().__init__(
            "entity_state_snapshot",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.get_state = self.create_client(
            GetEntityState, "/gazebo/get_entity_state")
        if not self.get_state.wait_for_service(timeout_sec=20.0):
            raise RuntimeError("service not available: /gazebo/get_entity_state")

    def _call(self, client, request, timeout: float = 10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("entity service call timed out")
        result = future.result()
        if result is None:
            raise RuntimeError("entity service returned None")
        return result

    def entity(self, name: str) -> dict:
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        result = self._call(self.get_state, request)
        pose = result.state.pose
        twist = result.state.twist
        return {
            "success": bool(result.success),
            "pose": [
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w,
            ],
            "twist": [
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z,
            ],
        }

    def controllers(self, robot_id: str) -> dict:
        name = f"/{robot_id}/controller_manager/list_controllers"
        client = self.create_client(ListControllers, name)
        if not client.wait_for_service(timeout_sec=10.0):
            return {"error": f"service not available: {name}"}
        request = ListControllers.Request()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        result = future.result()
        if result is None:
            return {"error": "list_controllers returned None"}
        return {item.name: item.state for item in result.controller}

    def snapshot(self, entities: list[str], robots: list[str],
                 include_controllers: bool) -> dict:
        now = self.get_clock().now().nanoseconds / 1e9
        data = {
            "sim_time": now,
            "entities": {name: self.entity(name) for name in entities},
            "controllers": {},
        }
        if include_controllers:
            data["controllers"] = {robot["id"]: self.controllers(robot["id"])
                                   for robot in robots}
        return data

    def wait_for_clock(self, wall_timeout: float = 30.0) -> None:
        deadline = time.monotonic() + wall_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.get_clock().now().nanoseconds > 0:
                return
        raise TimeoutError("sim clock did not start")

    def wait_sim(self, seconds: float, wall_timeout: float) -> None:
        start = self.get_clock().now()
        deadline = time.monotonic() + wall_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            if elapsed >= seconds:
                return
        raise TimeoutError(
            f"sim time did not advance {seconds}s within {wall_timeout}s")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--layout", default="config/world_layout.yaml")
    parser.add_argument("--robots", default="config/robots.yaml")
    parser.add_argument("--bringup", default="config/bringup.yaml")
    parser.add_argument("--out", required=True)
    parser.add_argument("--wait-sim", type=float, default=0.0)
    parser.add_argument("--wall-timeout", type=float, default=120.0)
    parser.add_argument("--no-controllers", action="store_true")
    args = parser.parse_args()

    entities = expected_entities(
        Path(args.layout), Path(args.robots), Path(args.bringup))
    robots = yaml.safe_load(Path(args.robots).read_text(encoding="utf-8"))["robots"]

    rclpy.init()
    node = Snapshot()
    try:
        node.wait_for_clock()
        t0 = node.snapshot(entities, robots, not args.no_controllers)
        if args.wait_sim > 0:
            node.wait_sim(args.wait_sim, args.wall_timeout)
            t30 = node.snapshot(entities, robots, not args.no_controllers)
        else:
            t30 = None
        output = {
            "schema_version": 1,
            "run_id": os.environ.get("EXP6_RUN_ID", ""),
            "entities_expected": entities,
            "t0": t0,
            "t30": t30,
        }
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        missing = [name for name, item in t0["entities"].items()
                   if not item["success"]]
        bad_controllers = []
        for robot_id, states in t0["controllers"].items():
            if "error" in states:
                bad_controllers.append(f"{robot_id}:{states['error']}")
            else:
                bad_controllers.extend(
                    f"{robot_id}:{name}={state}"
                    for name, state in states.items() if state != "active")
        print(f"wrote {out} (missing={len(missing)}, bad_controllers={len(bad_controllers)})")
        if missing:
            print("  missing:", ", ".join(missing))
        if bad_controllers:
            print("  controllers:", ", ".join(bad_controllers))
        return 0 if not missing and not bad_controllers else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
