#!/usr/bin/env python3
"""SCAN-style local planner for route-guided quadruped navigation.

Same interface as the EGO reference-path adapter:
  in : /navigation/global_path_local, /navigation/odometry, /cloud_registered
  out: /navigation/local_trajectory, /navigation/planner_ready,
       /navigation/planner_rejection

Algorithm (SCAN-Planner style):
  * project the live cloud into a rolling 2D grid around the body, using the
    route's height as the reference so stairs are not treated as obstacles;
  * pick a collision-checked local target `planning_horizon` metres along the
    global route (fall back to shorter horizons);
  * run A* with an inflated footprint on the local grid and shortcut the
    result into a short polyline for the coordinator's pure-pursuit tracker.
"""
import heapq
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ScanPlanner(Node):
    def __init__(self):
        super().__init__("scan_planner")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.frame = p("local_frame", "camera_init")
        self.horizon = float(p("planning_horizon", 2.0))
        self.grid_size = float(p("grid_size", 6.0))
        self.res = float(p("resolution", 0.1))
        self.robot_radius = float(p("robot_radius", 0.19))
        self.clearance = float(p("collision_clearance", 0.01))
        self.z_below = float(p("obstacle_z_below", -0.10))
        self.z_above = float(p("obstacle_z_above", 0.45))
        self.z_top = float(p("obstacle_z_top", 1.30))
        self.max_range = float(p("max_obstacle_range", 6.0))
        self.max_expansions = int(p("max_expansions", 20000))
        self.rate_hz = float(p("replan_rate", 10.0))

        self.route = None
        self.route_stamp = 0.0
        self.route_lost_at = 0.0
        self.odom = None
        self.cloud = None
        self.cloud_stamp = 0.0
        self.ready = False
        tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "/navigation/global_path_local", self.on_route, tl)
        self.create_subscription(Odometry, "/navigation/odometry", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/cloud_registered", self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/localization_ready", self.on_ready, 10)
        self.path_pub = self.create_publisher(Path, "/navigation/local_trajectory", 10)
        self.ready_pub = self.create_publisher(Bool, "/navigation/planner_ready", 10)
        self.reject_pub = self.create_publisher(String, "/navigation/planner_rejection", 10)
        self.target_pub = self.create_publisher(PoseStamped, "/scan_planner/local_target", 10)
        self.marker_pub = self.create_publisher(Marker, "/scan_planner/local_path", 10)
        self.create_timer(1.0 / self.rate_hz, self.plan)
        self.last_reject = ""
        self.reject_wall = 0.0

    def on_route(self, msg):
        if msg.header.frame_id == self.frame and msg.poses:
            self.route = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                                   for p in msg.poses])
            self.route_stamp = time.monotonic()
            self.route_lost_at = 0.0
        elif not msg.poses and self.route is not None and self.route_lost_at == 0.0:
            # The coordinator clears and re-publishes the route on a global
            # retry. Keep the last valid route for a short grace period so the
            # planner does not drop `planner_ready` for a single empty message.
            self.route_lost_at = time.monotonic()

    def on_odom(self, msg):
        if msg.header.frame_id == self.frame:
            self.odom = msg

    def on_cloud(self, msg):
        try:
            arr = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True)
            if arr.size:
                if arr.dtype.names:
                    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1)
                else:
                    xyz = np.asarray(arr, dtype=float).reshape(-1, arr.shape[-1])[:, :3]
                self.cloud = xyz
                self.cloud_stamp = time.monotonic()
        except Exception as exc:  # pragma: no cover
            self.get_logger().warn(f"cloud parse failed: {exc}")

    def on_ready(self, msg):
        self.ready = bool(msg.data)

    def reject(self, reason):
        now = time.monotonic()
        out = Path()
        out.header.frame_id = self.frame
        out.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(out)
        self.ready_pub.publish(Bool(data=False))
        self.reject_pub.publish(String(data=reason))
        if reason != self.last_reject or now - self.reject_wall > 3.0:
            self.get_logger().warn(f"SCAN planner: {reason}")
            self.last_reject = reason
            self.reject_wall = now

    def plan(self):
        if self.route is None or len(self.route) < 2 or (
                self.route_lost_at and time.monotonic() - self.route_lost_at > 1.5):
            self.reject("no global route")
            return
        if self.odom is None or self.cloud is None:
            self.reject("waiting for odometry / cloud")
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        odom_stamp = (self.odom.header.stamp.sec +
                      self.odom.header.stamp.nanosec * 1e-9)
        if abs(now - odom_stamp) > 1.0:
            self.reject("stale odometry")
            return
        if time.monotonic() - self.cloud_stamp > 1.0:
            self.reject("stale point cloud")
            return
        if not self.ready:
            self.reject("localization not ready")
            return

        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        p = self.odom.pose.pose.position
        robot = np.array([p.x, p.y, p.z])

        # projection onto the route
        a = self.route[:-1]
        d = self.route[1:] - a
        u = np.clip(np.sum((robot - a) * d, axis=1) /
                    np.maximum(np.sum(d * d, axis=1), 1e-9), 0.0, 1.0)
        proj = a + u[:, None] * d
        idx = int(np.argmin(np.sum((proj - robot) ** 2, axis=1)))
        base = proj[idx]
        s0 = np.sum(np.linalg.norm(d[:idx + 1], axis=1)) - np.linalg.norm(proj[idx] - a[idx])
        target, control = None, None
        for horizon in (self.horizon, 0.65 * self.horizon, 0.40 * self.horizon):
            target, control = self.point_at(proj, idx, s0, horizon)
            if target is not None:
                break
        if target is None:
            self.reject("route too short")
            return

        occ, origin, shape = self.build_grid(robot)
        if occ is None:
            self.reject("empty cloud")
            return
        infl = int(math.ceil((self.robot_radius + self.clearance) / self.res))
        free = ~self.dilate(occ, infl)
        start = self.cell(robot[:2], origin)
        goal = self.cell(target[:2], origin)
        if not self.inside(start, shape) or not self.inside(goal, shape):
            self.reject("target outside local grid")
            return
        # allow the robot to leave its own inflated footprint
        free = self.clear_disk(free, start, int(math.ceil(0.45 / self.res)))
        if not self.inside(goal, shape):
            self.reject("target outside local grid")
            return
        if not free[goal[1], goal[0]]:
            if not occ[goal[1], goal[0]]:
                # Only the inflation blocks it; the global route certifies the
                # cell, so let the local planner reach the exact end point.
                free = self.clear_disk(free, goal, infl + 1)
            else:
                goal = self.nearest_free(free, goal, int(math.ceil(0.45 / self.res)))
                if goal is None:
                    self.reject("local target blocked")
                    return
        cells = self.astar(free, start, goal)
        if cells is None:
            # Narrow stairs: the inflated grid can close a corridor that the
            # certified global route already traverses. Fall back to the
            # straight route segment when it is collision free.
            if self.line_free(free, start, goal):
                cells = [start, goal]
            else:
                self.reject("A* failed in local grid")
                return
        cells = self.shortcut(cells, free)
        pts = [robot.copy()]
        for cx, cy in cells[1:]:
            pts.append(np.array([origin[0] + (cx + 0.5) * self.res,
                                 origin[1] + (cy + 0.5) * self.res, 0.0]))
        pts = self.fill_z(pts, robot[2])
        self.publish(pts, target)
        self.publish_marker(pts, target)

    def point_at(self, proj, idx, s0, horizon):
        remaining = horizon
        pos = proj[idx].copy()
        for j in range(idx, len(self.route) - 1):
            seg = np.linalg.norm(self.route[j + 1] - self.route[j])
            if remaining <= seg:
                t = remaining / max(seg, 1e-9)
                pos = self.route[j] + t * (self.route[j + 1] - self.route[j])
                return pos, pos
            remaining -= seg
        return proj[-1].copy(), proj[-1].copy()

    def route_relative_z(self, xy):
        """Height of the route body centre nearest to each xy point."""
        route = self.route
        a = route[:-1, :2]
        seg = route[1:, :2] - a
        l2 = np.maximum((seg * seg).sum(1), 1e-9)
        out = np.empty(len(xy))
        for i in range(0, len(xy), 4000):
            p = xy[i:i + 4000]
            v = p[:, None, :] - a[None, :, :]
            u = np.clip((v * seg[None, :, :]).sum(2) / l2[None, :], 0.0, 1.0)
            q = a[None, :, :] + u[..., None] * seg[None, :, :]
            dist = ((q - p[:, None, :]) ** 2).sum(2)
            j = dist.argmin(1)
            out[i:i + 4000] = (route[j, 2] +
                               u[np.arange(len(p)), j] * (route[j + 1, 2] - route[j, 2]))
        return out

    def build_grid(self, robot):
        cloud = self.cloud
        if len(cloud) > 12000:
            cloud = cloud[:: max(1, len(cloud) // 12000)]
        dx = cloud[:, 0] - robot[0]
        dy = cloud[:, 1] - robot[1]
        near = (np.abs(dx) < self.max_range) & (np.abs(dy) < self.max_range)
        if not np.any(near):
            return None, None, None
        pts = cloud[near]
        zrel = pts[:, 2] - self.route_relative_z(pts[:, :2])
        # keep walls/upper body above the route; ignore treads and the ground
        obstacle = (zrel > self.z_above) & (zrel < self.z_top)
        n = int(round(self.grid_size / self.res))
        origin = np.array([robot[0] - self.grid_size / 2.0,
                           robot[1] - self.grid_size / 2.0])
        occ = np.zeros((n, n), dtype=bool)
        ix = np.floor((pts[obstacle, 0] - origin[0]) / self.res).astype(np.int64)
        iy = np.floor((pts[obstacle, 1] - origin[1]) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        occ[iy[ok], ix[ok]] = True
        return occ, origin, (n, n)

    def cell(self, xy, origin):
        return (int(math.floor((xy[0] - origin[0]) / self.res)),
                int(math.floor((xy[1] - origin[1]) / self.res)))

    @staticmethod
    def inside(c, shape):
        return 0 <= c[0] < shape[1] and 0 <= c[1] < shape[0]

    def dilate(self, occ, radius_cells):
        out = occ.copy()
        r = radius_cells
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                shifted = np.zeros_like(occ)
                ys = slice(max(0, dy), occ.shape[0] + min(0, dy))
                xs = slice(max(0, dx), occ.shape[1] + min(0, dx))
                ys0 = slice(max(0, -dy), occ.shape[0] + min(0, -dy))
                xs0 = slice(max(0, -dx), occ.shape[1] + min(0, -dx))
                shifted[ys, xs] = occ[ys0, xs0]
                out |= shifted
        return out

    def nearest_free(self, free, goal, radius_cells):
        gx, gy = goal
        best = None
        best_d = 1e9
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                x, y = gx + dx, gy + dy
                if 0 <= x < free.shape[1] and 0 <= y < free.shape[0] and free[y, x]:
                    d = dx * dx + dy * dy
                    if d < best_d:
                        best_d = d
                        best = (x, y)
        return best

    def clear_disk(self, free, center, radius_cells):
        out = free.copy()
        cx, cy = center
        n = radius_cells
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                if dx * dx + dy * dy > n * n:
                    continue
                x, y = cx + dx, cy + dy
                if 0 <= x < out.shape[1] and 0 <= y < out.shape[0]:
                    out[y, x] = True
        return out

    def astar(self, free, start, goal):
        n_rows, n_cols = free.shape
        sx, sy = start
        gx, gy = goal
        if not free[sy, sx]:
            return None
        open_heap = [(math.hypot(gx - sx, gy - sy), 0.0, (sx, sy))]
        came = {}
        cost = {(sx, sy): 0.0}
        neigh = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        expansions = 0
        while open_heap:
            _, g, cur = heapq.heappop(open_heap)
            if cur == (gx, gy):
                path = [cur]
                while cur in came:
                    cur = came[cur]
                    path.append(cur)
                return path[::-1]
            if g > cost.get(cur, 1e9):
                continue
            expansions += 1
            if expansions > self.max_expansions:
                return None
            cx, cy = cur
            for dx, dy, step in neigh:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < n_cols and 0 <= ny < n_rows) or not free[ny, nx]:
                    continue
                if dx and dy and not (free[cy, nx] and free[ny, cx]):
                    continue
                ng = g + step
                if ng < cost.get((nx, ny), 1e9):
                    cost[(nx, ny)] = ng
                    came[(nx, ny)] = cur
                    heapq.heappush(open_heap, (ng + math.hypot(gx - nx, gy - ny), ng, (nx, ny)))
        return None

    @staticmethod
    def line_free(free, a, b):
        x0, y0 = a
        x1, y1 = b
        n = max(abs(x1 - x0), abs(y1 - y0)) + 1
        for i in range(n + 1):
            t = i / max(1, n)
            x = int(round(x0 + (x1 - x0) * t))
            y = int(round(y0 + (y1 - y0) * t))
            if not free[y, x]:
                return False
        return True

    def shortcut(self, cells, free):
        if len(cells) < 3:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.line_free(free, cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def fill_z(self, pts, z_ref):
        # The coordinator projects in 3D. Keep the local path at the current
        # body height so a climbing robot is not reported as >0.5 m off the
        # trajectory just because the route reference is one step ahead.
        out = []
        for p in pts:
            q = p.copy()
            q[2] = z_ref
            out.append(q)
        return out

    def publish(self, pts, target):
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for p in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(p[0])
            ps.pose.position.y = float(p[1])
            ps.pose.position.z = float(p[2])
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        self.ready_pub.publish(Bool(data=len(msg.poses) >= 2))
        self.reject_pub.publish(String(data="ok"))

        t = PoseStamped()
        t.header = msg.header
        t.pose.position.x = float(target[0])
        t.pose.position.y = float(target[1])
        t.pose.position.z = float(target[2])
        t.pose.orientation.w = 1.0
        self.target_pub.publish(t)

    def publish_marker(self, pts, target):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "scan_planner"
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
        for p in pts:
            m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
        self.marker_pub.publish(m)


def main():
    rclpy.init()
    node = ScanPlanner()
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
