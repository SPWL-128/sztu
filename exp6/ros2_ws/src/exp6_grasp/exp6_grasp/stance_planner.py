#!/usr/bin/env python3
"""Plan a grasp stance from a detected block pose (ADR-0007).

The demo stance is on the block-front normal: ``stance = block - d * normal``
with the robot yaw equal to ``normal``.  That gives a head-on grasp instead of
an approach angle sampled around the dog->block bearing.  The old bearing
sampling is kept as a fallback when the normal candidates have no clearance.
"""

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
        self.declare_parameter("world_layout", "")
        self.declare_parameter("maps_dir", "")
        self.declare_parameter("floor_z", 0.0605)
        self.declare_parameter("footprint_radius", 0.26)
        self.declare_parameter("stance_clearance", 0.05)
        self.declare_parameter("exclude_block_radius", 0.10)
        # Keep the dog body height only; tabletop points sit above 0.7 m and
        # would otherwise dominate the nearest-obstacle query.
        self.declare_parameter("map_max_height", 0.55)
        self.declare_parameter("preferred_yaw", 0.0)

        root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        config = _yaml(Path(str(self.get_parameter("config_file").value)))
        grasp_point = config.get("grasp_point") or {}
        self.nominal = float(grasp_point.get("standoff_nominal", 0.59))
        self.minimum = float(grasp_point.get("standoff_min", 0.57))
        self.maximum = float(grasp_point.get("standoff_max", 0.60))
        self.reach_margin = float(grasp_point.get("reach_margin", 0.05))
        self.max_reach = float((config.get("grasp") or {}).get("max_reach", 0.65))
        self.samples = int(grasp_point.get("approach_samples", 9))
        self.standoff_samples = int(grasp_point.get("standoff_samples", 3))
        self.max_yaw_delta = float(
            grasp_point.get("max_approach_yaw_delta", 1.047))
        self.footprint = float(self.get_parameter("footprint_radius").value)
        self.clearance_min = float(
            self.get_parameter("stance_clearance").value)
        self.exclude_radius = float(
            self.get_parameter("exclude_block_radius").value)
        self.default_preferred_yaw = float(
            self.get_parameter("preferred_yaw").value)

        map_path = str(self.get_parameter("map_path").value)
        if not map_path:
            map_path = str(root / "assets" / "maps" / "exp6_nav_F1.pcd")
        floor_z = float(self.get_parameter("floor_z").value)
        max_height = float(self.get_parameter("map_max_height").value)
        self.map = MapClearance(
            Path(map_path), floor_z, max_height=max_height)
        self.maps: dict[str, MapClearance] = {"F1": self.map}
        layout_path = str(self.get_parameter("world_layout").value)
        maps_dir = str(self.get_parameter("maps_dir").value)
        self.maps_dir = (Path(maps_dir) if maps_dir
                         else root / "assets" / "maps")
        self.world_layout = (_yaml(Path(layout_path))
                             if layout_path and Path(layout_path).is_file()
                             else {})
        self.default_floor_z = floor_z
        self.map_max_height = max_height
        # F2+ maps are loaded lazily on the first PlanStance for that floor:
        # preloading two PCDs at startup competes with gazebo_ros2_control's
        # robot_state_publisher query and can stall controller_manager init.
        self.create_service(PlanStance, "grasp/plan_stance", self._on_plan)
        self.get_logger().info(
            f"stance_planner ready map={map_path} floors={sorted(self.maps)} "
            f"standoff=[{self.minimum},{self.maximum}] nominal={self.nominal} "
            f"footprint={self.footprint:.2f} clearance={self.clearance_min:.2f}")

    def _candidate(self, block, base, angle: float, standoff: float,
                   tree, angle_delta: float | None = None):
        block_x = float(block.position.x)
        block_y = float(block.position.y)
        stance_x = block_x - standoff * math.cos(angle)
        stance_y = block_y - standoff * math.sin(angle)
        if tree is None:
            return None
        nearest = float(tree.query([stance_x, stance_y])[0])
        footprint_clearance = nearest - self.footprint
        if angle_delta is None:
            angle_delta = abs(_wrap(angle - math.atan2(
                block_y - float(base.position.y),
                block_x - float(base.position.x))))
        return {
            "x": stance_x,
            "y": stance_y,
            "z": float(base.position.z),
            "yaw": _wrap(angle),
            "standoff": standoff,
            "clearance": footprint_clearance,
            "angle_delta": angle_delta,
        }

    def _normal_candidates(self, block, base, normal: float, tree):
        standoffs = {self.minimum, self.nominal, self.maximum}
        if self.standoff_samples > 1:
            span = self.maximum - self.minimum
            for index in range(self.standoff_samples):
                standoffs.add(self.minimum + index * span
                              / (self.standoff_samples - 1))
        reach_limit = self.max_reach - self.reach_margin
        candidates = []
        for standoff in sorted(standoffs):
            if standoff > reach_limit:
                continue
            candidate = self._candidate(
                block, base, normal, standoff, tree, angle_delta=0.0)
            if candidate is None:
                continue
            if candidate["clearance"] < self.clearance_min:
                continue
            candidates.append(candidate)
        return candidates

    def _bearing_candidates(self, block, base, approach: float, tree):
        reach_limit = self.max_reach - self.reach_margin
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
        for angle in angles:
            for standoff in standoffs:
                if standoff > reach_limit:
                    continue
                candidate = self._candidate(
                    block, base, angle, standoff, tree)
                if candidate is None:
                    continue
                if candidate["clearance"] < self.clearance_min:
                    continue
                candidates.append(candidate)
        return candidates

    def _score(self, item):
        return (
            abs(item["standoff"] - self.nominal)
            + 0.25 * item["angle_delta"]
            - 0.05 * min(item["clearance"], 1.0)
        )

    def _floor_map(self, floor_id: str) -> MapClearance:
        fid = str(floor_id).strip().upper() or "F1"
        if fid in self.maps:
            return self.maps[fid]
        floor_cfg = next(
            (item for item in self.world_layout.get("floors") or []
             if str(item.get("id", "")).upper() == fid), None)
        if floor_cfg is None:
            return self.map
        pcd = self.maps_dir / f"exp6_nav_{fid}.pcd"
        if not pcd.is_file():
            return self.map
        try:
            self.maps[fid] = MapClearance(
                pcd, float(floor_cfg.get("surface_z",
                                         self.default_floor_z)),
                max_height=self.map_max_height)
            self.get_logger().info(
                f"loaded {fid} clearance map: {pcd}")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"floor {fid} clearance map unavailable: {exc}")
            return self.map
        return self.maps[fid]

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

        floor_id = (str(getattr(request, "floor", "")).strip().upper()
                    or "F1")
        floor_map = self._floor_map(floor_id)
        tree = floor_map.filtered(
            (float(block.position.x), float(block.position.y)),
            self.exclude_radius)
        if tree is None:
            response.error_code = "STANCE_UNREACHABLE"
            return response

        use_preferred = bool(getattr(request, "use_preferred_yaw", False))
        preferred = float(getattr(request, "preferred_yaw",
                                  self.default_preferred_yaw))
        normal = _wrap(preferred if use_preferred else approach)
        candidates = []
        fallback = False
        if use_preferred:
            candidates = self._normal_candidates(block, base, normal, tree)
            if not candidates:
                fallback = True
        if not candidates:
            candidates = self._bearing_candidates(block, base, approach, tree)
        if not candidates:
            self.get_logger().warn(
                f"no stance for {request.block_id}: normal={normal:.3f} "
                f"preferred={use_preferred} footprint={self.footprint:.2f} "
                f"clearance_min={self.clearance_min:.2f}")
            response.error_code = "STANCE_UNREACHABLE"
            return response

        best = min(candidates, key=self._score)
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
            f"stance for {request.block_id}: preferred={use_preferred} "
            f"fallback={fallback} normal={normal:.3f} "
            f"xy=({best['x']:.3f},{best['y']:.3f}) yaw={best['yaw']:.3f} "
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
