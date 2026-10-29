#!/usr/bin/env python3
"""Plan a grasp stance from a detected block pose (ADR-0007)."""

from __future__ import annotations

import math
import os
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from exp6_interfaces.srv import PlanStance

from .map_clearance import MapClearance


def _yaml(path: Path) -> dict:
    if not path.is_file():
        return {}
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class StancePlanner(Node):
    def __init__(self) -> None:
        super().__init__("stance_planner")
        self.declare_parameter("config_file", "")
        self.declare_parameter("map_path", "")
        self.declare_parameter("floor_z", 0.0605)
        self.declare_parameter("footprint_radius", 0.28)
        self.declare_parameter("stance_clearance", 0.20)
        self.declare_parameter("exclude_block_radius", 0.50)

        root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        config = _yaml(Path(str(self.get_parameter("config_file").value)))
        grasp_point = config.get("grasp_point") or {}
        self.nominal = float(grasp_point.get("standoff_nominal", 0.36))
        self.minimum = float(grasp_point.get("standoff_min", 0.30))
        self.maximum = float(grasp_point.get("standoff_max", 0.48))
        self.reach_margin = float(grasp_point.get("reach_margin", 0.06))
        self.max_reach = float((config.get("grasp") or {}).get("max_reach", 0.54))
        self.samples = int(grasp_point.get("approach_samples", 9))
        self.standoff_samples = int(grasp_point.get("standoff_samples", 3))
        self.max_yaw_delta = float(
            grasp_point.get("max_approach_yaw_delta", 1.047))
        self.footprint = float(self.get_parameter("footprint_radius").value)
        self.clearance_min = float(
            self.get_parameter("stance_clearance").value)
        self.exclude_radius = float(
            self.get_parameter("exclude_block_radius").value)

        map_path = str(self.get_parameter("map_path").value)
        if not map_path:
            map_path = str(root / "maps" / "exp6_nav_F1.pcd")
        floor_z = float(self.get_parameter("floor_z").value)
        self.map = MapClearance(Path(map_path), floor_z)
        self.create_service(PlanStance, "grasp/plan_stance", self._on_plan)
        self.get_logger().info(
            f"stance_planner ready map={map_path} "
            f"standoff=[{self.minimum},{self.maximum}] "
            f"nominal={self.nominal}")

    def _candidate(self, block, base, angle: float, standoff: float,
                   tree):
        block_x = float(block.position.x)
        block_y = float(block.position.y)
        stance_x = block_x - standoff * math.cos(angle)
        stance_y = block_y - standoff * math.sin(angle)
        if tree is None:
            return None
        nearest = float(tree.query([stance_x, stance_y])[0])
        footprint_clearance = nearest - self.footprint
        return {
            "x": stance_x,
            "y": stance_y,
            "z": float(base.position.z),
            "yaw": _wrap(angle),
            "standoff": standoff,
            "clearance": footprint_clearance,
            "angle_delta": abs(_wrap(angle - math.atan2(
                block_y - float(base.position.y),
                block_x - float(base.position.x)))),
        }

    def _on_plan(self, request, response):
        response.success = False
        block = request.block_map
        base = request.base_map
        dx = float(block.position.x) - float(base.position.x)
        dy = float(block.position.y) - float(base.position.y)
        distance = math.hypot(dx, dy)
        if distance < 0.10:
            response.error_code = "STANCE_BLOCK_TOO_CLOSE"
            return response
        approach = math.atan2(dy, dx)

        reach_limit = self.max_reach - self.reach_margin
        if self.nominal > reach_limit:
            response.error_code = "STANCE_UNREACHABLE"
            return response

        standoffs = [
            self.nominal + (index - (self.standoff_samples - 1) / 2.0)
            * ((self.maximum - self.minimum)
               / max(1, self.standoff_samples - 1))
            for index in range(self.standoff_samples)
        ]
        if self.standoff_samples <= 1:
            standoffs = [self.nominal]
        standoffs = [min(self.maximum, max(self.minimum, value))
                     for value in standoffs]
        if self.samples <= 1:
            angles = [approach]
        else:
            angles = [
                approach + self.max_yaw_delta
                * (2.0 * index / (self.samples - 1) - 1.0)
                for index in range(self.samples)
            ]

        candidates = []
        rejected_clearance = None
        tree = self.map.filtered(
            (float(block.position.x), float(block.position.y)),
            self.exclude_radius)
        for angle in angles:
            for standoff in standoffs:
                if standoff > reach_limit:
                    continue
                candidate = self._candidate(block, base, angle, standoff, tree)
                if candidate is None:
                    continue
                rejected_clearance = candidate["clearance"] \
                    if rejected_clearance is None else max(
                        rejected_clearance, candidate["clearance"])
                if candidate["clearance"] < self.clearance_min:
                    continue
                candidates.append(candidate)
        if not candidates:
            if rejected_clearance is not None:
                self.get_logger().warn(
                    f"no stance: best footprint clearance "
                    f"{rejected_clearance:.3f} < {self.clearance_min}")
            response.error_code = "STANCE_UNREACHABLE"
            return response

        def score(item):
            return (
                abs(item["standoff"] - self.nominal)
                + 0.25 * item["angle_delta"]
                - 0.05 * min(item["clearance"], 1.0)
            )

        best = min(candidates, key=score)
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        pose.pose.position.x = best["x"]
        pose.pose.position.y = best["y"]
        pose.pose.position.z = best["z"]
        pose.pose.orientation.z = math.sin(best["yaw"] / 2.0)
        pose.pose.orientation.w = math.cos(best["yaw"] / 2.0)
        response.stance_map = pose
        response.standoff_m = best["standoff"]
        response.clearance_m = best["clearance"]
        response.reachable = True
        response.success = True
        self.get_logger().info(
            f"stance for {request.block_id}: xy=({best['x']:.3f},"
            f"{best['y']:.3f}) yaw={best['yaw']:.3f} "
            f"standoff={best['standoff']:.3f} "
            f"clearance={best['clearance']:.3f}")
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StancePlanner()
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
