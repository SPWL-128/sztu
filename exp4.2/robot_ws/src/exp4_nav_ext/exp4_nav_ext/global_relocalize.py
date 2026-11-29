#!/usr/bin/env python3
"""Global relocalization for arbitrary initial poses (same floor or cross-floor).

Pipeline:
  1. load the PCD map, detect floor heights from the z histogram;
  2. accumulate a few seconds of /cloud_registered (camera_init) while standing;
  3. for every floor and a 360-degree yaw sweep, correlate vertical-wall 2D
     occupancy grids (zero-padded FFT) to get translation candidates;
  4. refine the best candidates with multi-scale ICP, score with a tight
     0.15 m inlier ratio, and publish the winner as /initialpose (body pose
     in map, including z and yaw);
  5. verify /localization_ready stays true; otherwise try the next candidate.
"""
import json
import math
import threading
import time

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool


def detect_floors(z, min_frac=0.02):
    hist, edges = np.histogram(z, bins=np.arange(z.min() - 0.1, z.max() + 0.1, 0.1))
    peaks = [(0.5 * (edges[i] + edges[i + 1]), c) for i, c in enumerate(hist)
             if c > max(300, min_frac * len(z))]
    out = []
    for zz, c in peaks:
        if out and zz - out[-1][0] < 0.6:
            if c > out[-1][1]:
                out[-1] = (zz, c)
            continue
        out.append((zz, c))
    return [float(z) for z, _ in out]


def grid_from_points(xy, origin, res, shape):
    ix = np.floor((xy[:, 0] - origin[0]) / res).astype(np.int64)
    iy = np.floor((xy[:, 1] - origin[1]) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < shape[1]) & (iy >= 0) & (iy < shape[0])
    grid = np.zeros(shape, dtype=np.float32)
    grid[iy[ok], ix[ok]] = 1.0
    return grid


def correlate(map_grid, src_grid):
    """Zero-padded cross-correlation; returns (shift_yx_cells, peak)."""
    ny, nx = map_grid.shape
    pad = (2 * ny, 2 * nx)
    corr = np.fft.irfft2(np.fft.rfft2(map_grid, s=pad) *
                         np.conj(np.fft.rfft2(src_grid, s=pad)), s=pad)
    idx = np.unravel_index(np.argmax(corr), corr.shape)
    return idx, float(corr[idx])


def refine_icp(src, tgt, init):
    cur = init.copy()
    for voxel in (0.8, 0.4, 0.2, 0.1):
        s = src.voxel_down_sample(voxel)
        t = tgt.voxel_down_sample(voxel)
        t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
        res = o3d.pipelines.registration.registration_icp(
            s, t, voxel * 1.5, cur,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(1e-6, 1e-6, 30))
        cur = res.transformation
    return cur


def tight_score(src, tgt, T):
    s = src.voxel_down_sample(0.15)
    pts = np.asarray(s.points)
    moved = (T[:3, :3] @ pts.T + T[:3, 3:4]).T
    q = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(moved))
    res = o3d.pipelines.registration.evaluate_registration(q, tgt, 0.15)
    return float(res.fitness), float(res.inlier_rmse)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        raise ValueError("invalid quaternion")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]
    ])


class GlobalRelocalize(Node):
    def __init__(self):
        super().__init__("exp4_global_relocalize")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.map_path = p("map_path", "")
        self.source_topic = p("source_topic", "/cloud_registered")
        self.odom_topic = p("odom_topic", "/Odometry")
        self.initial_pose_topic = p("initial_pose_topic", "/initialpose")
        self.accumulate_s = float(p("accumulate_seconds", 3.0))
        self.map_voxel = float(p("map_voxel", 0.15))
        self.source_voxel = float(p("source_voxel", 0.15))
        self.yaw_step = float(p("yaw_step_deg", 10.0))
        self.top_k = int(p("top_k", 12))
        self.min_fitness = float(p("min_fitness", 0.55))
        self.max_rmse = float(p("max_rmse", 0.10))
        self.verify_s = float(p("verify_seconds", 15.0))
        self.prior_z = float(p("prior_z", 0.0))
        self.report_path = p("report_path", "")
        self.max_source_points = int(p("max_source_points", 60000))

        self.lock = threading.Lock()
        self.clouds = []
        self.odom = None
        self.ready = False
        self.latest_pose = None
        self.published_pose = None
        self.done = False
        self.start_time = time.time()
        self.create_subscription(PointCloud2, self.source_topic, self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/localization_ready", self.on_ready, 10)
        self.create_subscription(PoseStamped, "/localization_3d", self.on_pose, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, self.initial_pose_topic, 10)
        self.worker = threading.Thread(target=self.pipeline, daemon=True)
        self.worker.start()

    def on_cloud(self, msg):
        try:
            arr = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True)
            if arr.size:
                if arr.dtype.names:
                    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1)
                else:
                    xyz = np.asarray(arr, dtype=float).reshape(-1, arr.shape[-1])[:, :3]
                with self.lock:
                    self.clouds.append(xyz)
                    if len(self.clouds) > 200:
                        self.clouds.pop(0)
        except Exception as exc:  # pragma: no cover - defensive
            self.get_logger().warn(f"point cloud parse failed: {exc}")

    def on_odom(self, msg):
        self.odom = msg

    def on_ready(self, msg):
        self.ready = bool(msg.data)

    def on_pose(self, msg):
        self.latest_pose = msg.pose

    def collect(self):
        deadline = time.time() + 30.0
        while time.time() < deadline:
            with self.lock:
                n = len(self.clouds)
                t0 = self.start_time
            if n >= 10 and time.time() - t0 >= self.accumulate_s and self.odom is not None:
                break
            time.sleep(0.1)
        with self.lock:
            if not self.clouds:
                raise RuntimeError("no point cloud received")
            src = np.vstack(self.clouds[-60:])
        return src

    def build_map(self):
        cloud = o3d.io.read_point_cloud(self.map_path)
        if len(cloud.points) == 0:
            raise RuntimeError(f"empty map: {self.map_path}")
        cloud = cloud.voxel_down_sample(self.map_voxel)
        cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
        pts = np.asarray(cloud.points)
        nrm = np.asarray(cloud.normals)
        floors = detect_floors(pts[:, 2])
        if self.prior_z:
            floors = [f for f in floors if abs(f - self.prior_z) < 1.0] or floors
        return cloud, pts, np.abs(nrm[:, 2]) < 0.5, floors

    def pipeline(self):
        try:
            if not self.map_path:
                raise RuntimeError("map_path parameter is required")
            t0 = time.time()
            raw = self.collect()
            self.get_logger().info(f"accumulated {len(raw)} points in {time.time()-t0:.1f}s")
            src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(raw))
            src = src.voxel_down_sample(self.source_voxel)
            if len(src.points) > self.max_source_points:
                idx = np.random.choice(len(src.points), self.max_source_points, replace=False)
                src = src.select_by_index(idx)
            src.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
            sp = np.asarray(src.points)
            sn = np.asarray(src.normals)
            # A quadruped's own floor is at most ~0.9 m below the LiDAR.
            # Looking further would pick up the floor below through a stairwell.
            low = sp[(sp[:, 2] > -0.9) & (sp[:, 2] < 0.3)]
            if len(low) < 100:
                low = sp[sp[:, 2] < 0.8]
            floor_hist, floor_edges = np.histogram(low[:, 2], bins=np.arange(
                low[:, 2].min() - 0.1, low[:, 2].max() + 0.1, 0.1))
            best_bin = int(np.argmax(floor_hist))
            src_floor = min(0.1, max(-0.9, 0.5 * (floor_edges[best_bin] + floor_edges[best_bin + 1])))
            src_local = sp.copy()
            src_local[:, 2] -= src_floor
            src_local_pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(src_local))
            src_local_pc.estimate_normals(
                o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
            src_wall = sp[np.abs(sn[:, 2]) < 0.5][:, :2]

            cloud, pts, vertical, floors = self.build_map()
            self.get_logger().info(
                f"source floor z={src_floor:.2f}, floors(map)={floors_text(floors)}")
            res = 0.25
            lo = pts[:, :2].min(0) - 1.0
            hi = pts[:, :2].max(0) + 1.0
            shape = (int(math.ceil((hi[1] - lo[1]) / res)),
                     int(math.ceil((hi[0] - lo[0]) / res)))
            rot_wall = src_wall
            cands = []
            for fz in floors:
                band = pts[(pts[:, 2] > fz - 0.2) & (pts[:, 2] < fz + 2.2) & vertical]
                if len(band) < 200:
                    continue
                mg = grid_from_points(band[:, :2], lo, res, shape)
                mg = mg + np.roll(mg, 1, 0) + np.roll(mg, -1, 0) + np.roll(mg, 1, 1) + np.roll(mg, -1, 1)
                for yaw_deg in np.arange(0.0, 360.0, self.yaw_step):
                    yaw = math.radians(yaw_deg)
                    R = np.array([[math.cos(yaw), -math.sin(yaw)],
                                  [math.sin(yaw), math.cos(yaw)]])
                    xy = rot_wall @ R.T
                    sg = grid_from_points(xy, lo, res, shape)
                    if sg.sum() < 40:
                        continue
                    (iy, ix), peak = correlate(mg, sg)
                    ny, nx = shape
                    ky = iy if iy <= ny else iy - 2 * ny
                    kx = ix if ix <= nx else ix - 2 * nx
                    tx, ty = kx * res, ky * res
                    cands.append((peak / sg.sum(), fz, yaw, tx, ty))
            cands.sort(key=lambda c: -c[0])
            uniq = []
            for c in cands:
                if any(abs(c[2] - u[2]) < 0.26 and math.hypot(c[3] - u[3], c[4] - u[4]) < 1.0
                       and abs(c[1] - u[1]) < 0.3 for u in uniq):
                    continue
                uniq.append(c)
                if len(uniq) >= self.top_k:
                    break
            self.get_logger().info(f"{len(cands)} coarse candidates, refining {len(uniq)}")
            results = []
            for score0, fz, yaw, tx, ty in uniq:
                tgt_full = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(
                    pts[(pts[:, 2] > fz - 0.2) & (pts[:, 2] < fz + 2.2)]))
                tgt_full.estimate_normals(
                    o3d.geometry.KDTreeSearchParamHybrid(radius=0.4, max_nn=30))
                T0 = np.eye(4)
                T0[:3, :3] = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                                       [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
                T0[0, 3], T0[1, 3], T0[2, 3] = tx, ty, fz
                T = refine_icp(src_local_pc, tgt_full, T0)
                fit, rmse = tight_score(src_local_pc, tgt_full, T)
                yaw_est = math.atan2(T[1, 0], T[0, 0])
                results.append({"fitness": fit, "rmse": rmse, "floor": fz,
                                "transform": T.tolist(), "yaw": yaw_est,
                                "coarse": score0})
                self.get_logger().info(
                    f"cand fz={fz:.2f} yaw={math.degrees(yaw_est):6.1f} "
                    f"t=({T[0,3]:.2f},{T[1,3]:.2f},{T[2,3]:.2f}) "
                    f"fit={fit:.3f} rmse={rmse:.3f}")
            results.sort(key=lambda r: -r["fitness"])
            good = [r for r in results if r["fitness"] >= self.min_fitness
                    and r["rmse"] <= self.max_rmse]
            if not good:
                self.get_logger().warn("no candidate passed the tight fitness gate")
                good = results[:1]
            ok = False
            chosen = None
            for r in good:
                chosen = r
                if self.publish_candidate(r):
                    ok = self.wait_ready(self.verify_s)
                    if ok:
                        break
            report = {
                "map": self.map_path,
                "floors": floors,
                "source_floor": float(src_floor),
                "candidates": results,
                "chosen": chosen,
                "verified": ok,
                "elapsed_s": round(time.time() - t0, 2),
            }
            text = json.dumps(report, indent=2, ensure_ascii=False)
            print(text)
            if self.report_path:
                with open(self.report_path, "w") as fh:
                    fh.write(text)
            self.get_logger().info("relocalization verified" if ok else "relocalization NOT verified")
        except Exception as exc:
            self.get_logger().error(f"global relocalization failed: {exc}")
        finally:
            self.done = True

    def publish_candidate(self, r):
        if self.odom is None:
            return False
        T_map_odom = np.array(r["transform"])
        q = self.odom.pose.pose.orientation
        T_odom_body = np.eye(4)
        T_odom_body[:3, :3] = quat_to_matrix(q)
        T_odom_body[:3, 3] = [self.odom.pose.pose.position.x,
                              self.odom.pose.pose.position.y,
                              self.odom.pose.pose.position.z]
        T = T_map_odom @ T_odom_body
        yaw = math.atan2(T[1, 0], T[0, 0])
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(T[0, 3])
        msg.pose.pose.position.y = float(T[1, 3])
        msg.pose.pose.position.z = float(T[2, 3])
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        for i in range(6):
            msg.pose.covariance[i * 6 + i] = 0.05
        self.pub.publish(msg)
        self.published_pose = np.array([T[0, 3], T[1, 3], T[2, 3]])
        self.get_logger().info(
            f"published /initialpose at ({T[0,3]:.2f},{T[1,3]:.2f},{T[2,3]:.2f}) "
            f"yaw={math.degrees(yaw):.1f} deg fitness={r['fitness']:.3f}")
        self.ready = False
        return True

    def wait_ready(self, seconds):
        deadline = time.time() + seconds
        ok_since = None
        while time.time() < deadline:
            if self.ready:
                if ok_since is None:
                    ok_since = time.time()
                elif time.time() - ok_since >= 3.0:
                    if self.latest_pose is not None and self.published_pose is not None:
                        p = self.latest_pose.position
                        err = math.dist((p.x, p.y, p.z), self.published_pose)
                        if err > 0.6:
                            self.get_logger().warn(
                                f"localization drifted {err:.2f} m from the seed; next candidate")
                            return False
                    return True
            else:
                ok_since = None
            time.sleep(0.1)
        return False


def floors_text(floors):
    return "[" + ", ".join(f"{z:.2f}" for z in floors) + "]"


def main():
    rclpy.init()
    node = GlobalRelocalize()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
