#!/usr/bin/env python3
"""实验二 拓展A：建图起点与定位起点不一致时的全局重定位。

背景
----
`open3d_loc` 的初始猜测来自参数 `initial_pose`，默认 `[0,0,0,0,0,0]`，
即"假设定位时机器人正站在建图起点、朝向与建图时一致"。一旦仿真/实车
在别的位置或别的朝向出生，ICP 会以错误的初值开始，fitness 长期低于
`initialization_fitness_threshold`，日志里只有 `rejected`，不产生
`map->camera_init`，Nav2 拿不到位姿。

本脚本实现三种改进（对应任务书 ①②③）：
  * `corr`    —— ③ 用离线 PCD 地图与在线点云投影成 2D 占据栅格，做
                 "旋转 yaw 候选 + 平移互相关"，一次性给出粗配准初值；
  * `multi`   —— ① 在 x/y/yaw 上采样多初值，依次发布 /initialpose，
                 全量扫描后按 /localization_3d_confidence 择优（含区分度判据）；
  * `chamfer` —— ① 的强化版：改用"紧容差 2D 打分"（扫描点到最近地图点的
                 距离场）直接给候选打分。原因是 open3d_loc 的 fitness 用
                 4×voxel 宽容差算内点比例，在本矩形房间里外墙占主导，
                 180° 镜像解也能拿到 0.79~0.83 的高分（真值 0.77），
                 而紧容差打分能把镜像解压到真值的 10 倍距离以上；
  * `corr+multi` / `chamfer+multi` —— ② 前者失败时回退到后者。

评估用真值来自仿真 `/odom/ground_truth`（world 系，建图起点即 world 原点）。

用法示例:
  python3 scripts/global_relocalize.py --map /path/exp2_raw.pcd --mode none --duration 40
  python3 scripts/global_relocalize.py --map /path/exp2_raw.pcd --mode chamfer
  python3 scripts/global_relocalize.py --map /path/exp2_raw.pcd --mode multi --coarse-step 2.0
"""
import argparse
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from scipy import ndimage
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32
import sensor_msgs_py.point_cloud2 as pc2


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


# ---------------------------------------------------------------- 点云工具
def read_pcd_xyz(path):
    """用 open3d 读 PCD，返回 Nx3 float64。"""
    import open3d as o3d
    cloud = o3d.io.read_point_cloud(str(path))
    pts = np.asarray(cloud.points, dtype=np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def ground_level(points, bin_size=0.05):
    """用 z 直方图的众数估计地面高度。返回 (地面 z, 峰值占比)。"""
    if not len(points):
        return 0.0, 0.0
    z = points[:, 2]
    lo, hi = float(z.min()), float(z.max())
    if hi - lo < bin_size:
        return lo, 0.0
    bins = np.arange(lo, hi + bin_size, bin_size)
    counts, edges = np.histogram(z, bins=bins)
    idx = int(np.argmax(counts))
    return float(0.5 * (edges[idx] + edges[idx + 1])), float(counts[idx] / len(z))


def occupancy_grid(points, z_lo, z_hi, resolution, origin=None, shape=None,
                   ground=None):
    """把点云投影成 XY 二值占据栅格。

    返回 (grid, origin_x, origin_y, width, height)。
    不传 origin/shape 时按 points 的 XY 包围盒新建栅格。
    """
    pts = points
    if ground is not None:
        z = pts[:, 2] - ground
    else:
        z = pts[:, 2]
    band = pts[(z >= z_lo) & (z <= z_hi)]
    xy = band[:, :2]
    if origin is None:
        origin_x = float(xy[:, 0].min()) - resolution
        origin_y = float(xy[:, 1].min()) - resolution
        width = int(math.floor((xy[:, 0].max() - origin_x) / resolution)) + 2
        height = int(math.floor((xy[:, 1].max() - origin_y) / resolution)) + 2
    else:
        origin_x, origin_y, width, height = origin
    grid = np.zeros((height, width), dtype=bool)
    if len(xy):
        xi = np.floor((xy[:, 0] - origin_x) / resolution).astype(np.int64)
        yi = np.floor((xy[:, 1] - origin_y) / resolution).astype(np.int64)
        ok = (xi >= 0) & (xi < width) & (yi >= 0) & (yi < height)
        grid[yi[ok], xi[ok]] = True
    return grid, origin_x, origin_y, width, height


def correlate(map_occ, tmpl):
    """二维互相关（FFT）。返回 cc，cc[i,j] 对应模板左上角落在 map 的 (i-h+1, j-w+1)。"""
    H, W = map_occ.shape
    h, w = tmpl.shape
    fh, fw = H + h - 1, W + w - 1
    F = np.fft.rfft2(map_occ.astype(np.float64), (fh, fw))
    G = np.fft.rfft2(tmpl[::-1, ::-1].astype(np.float64), (fh, fw))
    cc = np.fft.irfft2(F * G, (fh, fw))
    return cc[:H, :W]


def coarse_registration(map_occ, map_origin, resolution, scan_pts, scan_ground,
                        z_lo, z_hi, yaw_step_deg=15.0, min_pts=30):
    """③ 2D 投影互相关粗配准。

    返回 (best, scores)：best = dict(x, y, yaw_rad, score, tmpl_cells)
    x/y 是"把 scan 原点放到 map 的哪个位置"，即 map<-camera_init 的平移。
    """
    scores = []
    best = None
    yaws = np.deg2rad(np.arange(0.0, 360.0, yaw_step_deg))
    for yaw in yaws:
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, -s], [s, c]])
        xy = scan_pts[:, :2] @ rot.T
        z = scan_pts[:, 2] - scan_ground
        band = (z >= z_lo) & (z <= z_hi)
        xy = xy[band]
        if len(xy) < min_pts:
            continue
        ox = float(xy[:, 0].min()) - resolution
        oy = float(xy[:, 1].min()) - resolution
        w = int(math.floor((xy[:, 0].max() - ox) / resolution)) + 2
        h = int(math.floor((xy[:, 1].max() - oy) / resolution)) + 2
        tmpl = np.zeros((h, w), dtype=bool)
        xi = np.floor((xy[:, 0] - ox) / resolution).astype(np.int64)
        yi = np.floor((xy[:, 1] - oy) / resolution).astype(np.int64)
        ok = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
        tmpl[yi[ok], xi[ok]] = True
        n_tmpl = int(tmpl.sum())
        if n_tmpl == 0:
            continue
        cc = correlate(map_occ, tmpl)
        # 归一化：命中率
        hit = cc / float(n_tmpl)
        idx = int(np.argmax(hit))
        ii, jj = np.unravel_index(idx, hit.shape)
        s_row = int(ii) - h + 1
        s_col = int(jj) - w + 1
        dx = map_origin[0] + s_row * resolution - ox
        dy = map_origin[1] + s_col * resolution - oy
        entry = dict(yaw_deg=float(np.rad2deg(yaw)),
                     yaw=float(yaw),
                     x=float(dx), y=float(dy),
                     score=float(hit[ii, jj]),
                     tmpl_cells=n_tmpl)
        scores.append(entry)
        if best is None or entry["score"] > best["score"]:
            best = entry
    scores.sort(key=lambda e: -e["score"])
    return best, scores


# ------------------------------------------------- chamfer 打分（紧容差）
OOB_DIST = 1.0   # 落在栅格外的扫描点按 1.0 m 计（避免"甩出地图"的伪最优解）


def build_distance_field(occ, origin, resolution):
    """由地图占据栅格生成"到最近占据格"的距离场（米）。

    与 open3d_loc 的 fitness 不同：fitness 用 4×voxel 的宽容差算"内点比例"，
    在矩形房间里外墙主导，180° 镜像解也能拿到 0.98+；改用紧容差的
    "扫描点到最近地图点的距离"后，镜像解会因立柱/隔断错位而明显变差。
    """
    dist = ndimage.distance_transform_edt(~occ) * resolution
    return dict(dist=dist, origin=origin, shape=occ.shape,
                resolution=resolution)


def chamfer_score(field, scan_xy, x, y, yaw):
    """把扫描点按 (x, y, yaw) 放到地图上，返回 (均值距离, 90 分位, >25cm 比例)。

    注意：落到地图栅格外的点必须按"最差"计分（这里取 1.0 m），
    否则"把点云甩到地图外、只剩少数点落在墙上"的位姿会拿到 0 分而成为伪最优解。
    """
    c, s = math.cos(yaw), math.sin(yaw)
    wx = c * scan_xy[:, 0] - s * scan_xy[:, 1] + x
    wy = s * scan_xy[:, 0] + c * scan_xy[:, 1] + y
    res = field['resolution']
    ox, oy = field['origin']
    dist = field['dist']
    h, w = field['shape']
    xi = np.floor((wx - ox) / res).astype(np.int64)
    yi = np.floor((wy - oy) / res).astype(np.int64)
    ok = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
    d = np.full(len(wx), OOB_DIST)
    d[ok] = dist[yi[ok], xi[ok]]
    return (float(d.mean()), float(np.percentile(d, 90)),
            float((d > 0.25).mean()))


def chamfer_search(field, scan_xy, step, yaw_step_deg, x_min, x_max, y_min,
                   y_max, top_k, refine_step, refine_yaw_deg):
    """先粗网格再局部细化，返回按均值距离排序的候选列表。"""
    xs = np.arange(x_min, x_max + 1e-6, step)
    ys = np.arange(y_min, y_max + 1e-6, step)
    coarse = []
    for yaw_deg in np.arange(0.0, 360.0, yaw_step_deg):
        yaw = math.radians(yaw_deg)
        for x in xs:
            for y in ys:
                mean, p90, bad = chamfer_score(field, scan_xy, x, y, yaw)
                coarse.append((mean, p90, bad, float(x), float(y), yaw))
    coarse.sort(key=lambda e: (e[0], e[1]))
    refined = []
    for (mean0, p900, bad0, x0, y0, yaw0) in coarse[:top_k]:
        for dx in np.arange(-step, step + 1e-6, refine_step):
            for dy in np.arange(-step, step + 1e-6, refine_step):
                for dyaw in np.radians(np.arange(-refine_yaw_deg,
                                                 refine_yaw_deg + 1e-6,
                                                 refine_yaw_deg / 3.0)):
                    yaw = wrap(yaw0 + dyaw)
                    mean, p90, bad = chamfer_score(field, scan_xy, x0 + dx,
                                                   y0 + dy, yaw)
                    refined.append((mean, p90, bad, x0 + dx, y0 + dy, yaw))
    refined.sort(key=lambda e: (e[0], e[1]))
    return refined


# ---------------------------------------------------------------- ROS 节点
class Relocalizer(Node):
    def __init__(self):
        super().__init__('exp2_global_relocalize')
        # 注意：laser_mapping 用 RELIABLE + VOLATILE 发布 /cloud_registered，
        # 订阅端只能用"不比发布端更严"的 QoS。SensorData(BEST_EFFORT,VOLATILE)
        # 与 RELIABLE 发布端兼容；若订阅端写 TRANSIENT_LOCAL 会完全收不到数据。
        sensor_qos = qos_profile_sensor_data

        self.scan_pts = None
        self.scan_stamp = 0.0
        self.scan_frames = 0
        self.odom = None            # (x, y, yaw) in camera_init
        self.odom_stamp = 0.0
        self.confidence = None
        self.confidence_stamp = 0.0
        self.localized = None
        self.localized_stamp = 0.0
        self.gt = None
        self.gt_stamp = 0.0
        self.event_log = []

        self.pub_init = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(PointCloud2, '/cloud_registered',
                                 self.on_scan, sensor_qos)
        self.create_subscription(Odometry, '/Odometry', self.on_odom,
                                 sensor_qos)
        self.create_subscription(Float32, '/localization_3d_confidence',
                                 self.on_conf, 20)
        self.create_subscription(Odometry, '/odom/ground_truth',
                                 self.on_gt, 20)
        from geometry_msgs.msg import PoseStamped
        self.create_subscription(PoseStamped, '/localization_3d',
                                 self.on_loc, 20)

    # ---- 回调
    def on_scan(self, msg):
        arr = pc2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if arr.size == 0:
            return
        pts = np.asarray(arr, dtype=np.float64).reshape(-1, 3)
        if self.scan_pts is None:
            self.scan_pts = pts
        else:
            self.scan_pts = np.vstack([self.scan_pts, pts])
            # 只留最近 15 帧，避免内存膨胀
            keep = 400000
            if len(self.scan_pts) > keep:
                self.scan_pts = self.scan_pts[-keep:]
        self.scan_frames += 1
        self.scan_stamp = time.time()

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y,
                     yaw_from_quat(p.orientation))
        self.odom_stamp = time.time()

    def on_conf(self, msg):
        self.confidence = float(msg.data)
        self.confidence_stamp = time.time()

    def on_loc(self, msg):
        p = msg.pose
        self.localized = (p.position.x, p.position.y,
                          yaw_from_quat(p.orientation))
        self.localized_stamp = time.time()

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.gt_stamp = time.time()

    # ---- 工具
    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def publish_initial(self, x, y, yaw, frame='map'):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        self.pub_init.publish(msg)

    def probe(self, x, y, yaw, dwell, settle=1.5):
        """发布一个假设并驻留 dwell 秒，返回窗口内最大 confidence 与是否收敛。

        关键点：只把"本次发布之后新到达"的 /localization_3d 当作收敛证据，
        否则上一轮已经收敛时消息会残留，导致每次探测都被误判为"立即收敛"。
        """
        t0 = time.time()
        self.publish_initial(x, y, yaw)
        best_conf = 0.0
        converged = False
        while time.time() - t0 < dwell and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 < settle:
                continue
            if self.confidence is not None and self.confidence_stamp >= t0:
                best_conf = max(best_conf, self.confidence)
            if self.localized is not None and self.localized_stamp >= t0 and \
                    time.time() - self.localized_stamp < 0.6:
                converged = True
                break
        return best_conf, converged, time.time() - t0

    def gt_pose(self):
        return self.gt


def run_bench(args, node):
    """返回 dict：success/时间/误差等。"""
    result = dict(mode=args.mode, success=False, elapsed=0.0,
                  hypotheses=0, best_conf=0.0, err_xy=None, err_yaw=None,
                  converged_pose=None, gt_pose=None,
                  baseline_success=False, baseline_conf=0.0, csv_rows=[])
    t_start = time.time()
    t_improve_done = t_start
    rows = result['csv_rows']

    def snap(tag, x=None, y=None, yaw=None, conf=None, note=''):
        rows.append([round(time.time() - t_start, 3), tag,
                     '' if x is None else round(x, 3),
                     '' if y is None else round(y, 3),
                     '' if yaw is None else round(yaw, 4),
                     '' if conf is None else round(conf, 4), note])

    # ---------- 可选：先注入一个"错误的初始位姿"，复现失配现象
    if args.inject:
        ix, iy, iyaw = [float(v) for v in args.inject.replace(',', ' ').split()]
        iyaw = math.radians(iyaw)
        node.get_logger().info(
            f'注入错误初值: x={ix} y={iy} yaw={math.degrees(iyaw):.1f}deg')
        node.publish_initial(ix, iy, iyaw)
        snap('inject', ix, iy, iyaw, None, 'wrong_initial_pose')

    if args.baseline_wait > 0:
        node.get_logger().info(
            f'不做干预观察 {args.baseline_wait:.0f}s（默认初值/错误初值能否自行收敛）')
        t0 = time.time()
        last_snap = -1
        while time.time() - t0 < args.baseline_wait and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.confidence is not None:
                result['baseline_conf'] = max(result['baseline_conf'],
                                              node.confidence)
            if node.localized is not None and node.localized_stamp >= t0 and \
                    time.time() - node.localized_stamp < 0.6:
                result['baseline_success'] = True
            sec = int(time.time() - t0)
            if sec % 5 == 0 and sec != last_snap:
                last_snap = sec
                snap('baseline_watch', conf=node.confidence)
        node.get_logger().info(
            f'观察结束: 自行收敛={result["baseline_success"]} '
            f'最高 confidence={result["baseline_conf"]:.3f}')

    # ---------- 模式 none：只用默认初值，观察是否能自行收敛
    if args.mode in ('none', 'multi'):
        pass

    # ---------- 模式 corr / corr+multi：先做 2D 互相关粗配准
    if args.mode in ('corr', 'corr+multi'):
        node.get_logger().info('等待在线点云累积...')
        t_wait = time.time()
        while time.time() - t_wait < args.scan_wait and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.scan_frames >= args.scan_frames and node.odom is not None:
                break
        if node.scan_pts is None or node.odom is None:
            node.get_logger().error('没有拿到在线点云/里程计，无法粗配准')
            result['elapsed'] = time.time() - t_start
            return result
        t_corr = time.time()
        map_occ = args.map_occ
        best, scores = coarse_registration(
            map_occ, args.map_origin, args.map_res, node.scan_pts,
            args.scan_ground, args.scan_z_lo, args.scan_z_hi,
            yaw_step_deg=args.yaw_step)
        node.get_logger().info(
            f'2D 互相关粗配准完成（{time.time()-t_corr:.2f}s）：'
            f'x={best["x"]:.2f} y={best["y"]:.2f} '
            f'yaw={best["yaw_deg"]:.1f}deg score={best["score"]:.3f}')
        for i, s in enumerate(scores[:5]):
            node.get_logger().info(
                f'  候选{i+1}: x={s["x"]:.2f} y={s["y"]:.2f} '
                f'yaw={s["yaw_deg"]:.1f} score={s["score"]:.3f}')
        # 转成"机器人位姿"：T ∘ odom_from_base
        ox, oy, oyaw = node.odom
        c, s = math.cos(best['yaw']), math.sin(best['yaw'])
        bx = best['x'] + c * ox - s * oy
        by = best['y'] + s * ox + c * oy
        byaw = wrap(best['yaw'] + oyaw)
        snap('corr', bx, by, byaw, best['score'],
             f'yaw_deg={best["yaw_deg"]:.0f}')
        conf, conv, dt = node.probe(bx, by, byaw, args.verify)
        result['hypotheses'] += 1
        result['best_conf'] = max(result['best_conf'], conf)
        snap('corr_verify', bx, by, byaw, conf, f'conv={int(conv)}')
        node.get_logger().info(
            f'corr 初值验证：confidence={conf:.3f} 收敛={conv}')
        if conv:
            result['success'] = True
            t_improve_done = time.time()
        elif args.mode == 'corr+multi':
            node.get_logger().warn('corr 未收敛，回退到多假设搜索')

    # ---------- 模式 chamfer / chamfer+multi：紧容差 2D 打分直接选初值
    if args.mode in ('chamfer', 'chamfer+multi') and not result['success']:
        node.get_logger().info('等待在线点云累积...')
        t_wait = time.time()
        while time.time() - t_wait < args.scan_wait and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.scan_frames >= args.scan_frames and node.odom is not None:
                break
        if node.scan_pts is None or node.odom is None:
            node.get_logger().error('没有拿到在线点云/里程计，chamfer 无法工作')
        else:
            t_c = time.time()
            field = build_distance_field(args.map_occ, args.map_origin,
                                         args.resolution)
            zlo = args.scan_ground + args.scan_z_lo
            zhi = args.scan_ground + args.scan_z_hi
            band = node.scan_pts[(node.scan_pts[:, 2] >= zlo) &
                                 (node.scan_pts[:, 2] <= zhi)]
            scan_xy = band[:, :2]
            node.get_logger().info(
                f'chamfer 打分：地图栅格 {field["shape"]}，扫描带内 {len(scan_xy)} 点')
            if len(scan_xy) < 100:
                node.get_logger().warn('扫描带内点太少，放弃 chamfer')
            else:
                cands = chamfer_search(
                    field, scan_xy, args.chamfer_step, args.chamfer_yaw_step,
                    args.x_min, args.x_max, args.y_min, args.y_max,
                    args.chamfer_top, args.chamfer_refine_step,
                    args.chamfer_refine_yaw)
                result['hypotheses'] += len(cands)
                for c in cands[:5]:
                    node.get_logger().info(
                        '  chamfer 候选: x=%.2f y=%.2f yaw=%.1f° 均值=%.3fm '
                        'p90=%.3fm >25cm=%.3f'
                        % (c[3], c[4], math.degrees(c[5]), c[0], c[1], c[2]))
                best = cands[0]
                # 只跟"离最优 1m 以上"的候选比区分度，避免同一个极小的邻域
                rival = next((c for c in cands[1:]
                              if math.hypot(c[3] - best[3], c[4] - best[4]) > 1.0
                              and abs(wrap(c[5] - best[5])) > math.radians(20)),
                             None)
                margin = (rival[0] - best[0]) if rival else 9.99
                node.get_logger().info(
                    'chamfer 最优: x=%.2f y=%.2f yaw=%.1f° 均值=%.3fm '
                    'p90=%.3fm，次优(>1m 或 >20°)均值=%.3fm，区分度=%.3fm，'
                    '耗时 %.1fs'
                    % (best[3], best[4], math.degrees(best[5]), best[0], best[1],
                       (rival[0] if rival else -1.0), margin, time.time() - t_c))
                snap('chamfer_best', best[3], best[4], best[5], -best[0],
                     f'mean={best[0]:.3f} p90={best[1]:.3f}')
                if margin < args.chamfer_margin:
                    node.get_logger().warn(
                        'chamfer 判定不唯一（区分度 %.3f < %.3f），'
                        '拒绝给出重定位结果' % (margin, args.chamfer_margin))
                    result['fail_reason'] = 'chamfer 打分不唯一'
                else:
                    # 转成"机器人位姿"：H ∘ odom
                    ox, oy, oyaw = node.odom
                    c, s = math.cos(best[5]), math.sin(best[5])
                    bx = best[3] + c * ox - s * oy
                    by = best[4] + s * ox + c * oy
                    byaw = wrap(best[5] + oyaw)
                    conf, conv, _ = node.probe(bx, by, byaw, args.verify)
                    result['best_conf'] = max(result['best_conf'], conf)
                    snap('chamfer_verify', bx, by, byaw, conf, f'conv={int(conv)}')
                    node.get_logger().info(
                        f'chamfer 初值验证：confidence={conf:.3f} 收敛={conv}')
                    if conv:
                        result['success'] = True
                        result['best_pose'] = [bx, by, byaw]
                        t_improve_done = time.time()

    # ---------- 模式 multi / corr+multi / chamfer+multi 回退：多初值搜索
    if args.mode == 'multi' or (args.mode in ('corr+multi', 'chamfer+multi') and
                                not result['success']):
        node.get_logger().info('等待在线点云累积...')
        t_wait = time.time()
        while time.time() - t_wait < args.scan_wait and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.scan_frames >= args.scan_frames and node.odom is not None:
                break
        ox, oy, oyaw = node.odom if node.odom else (0.0, 0.0, 0.0)
        xs = np.arange(args.x_min, args.x_max + 1e-6, args.coarse_step)
        ys = np.arange(args.y_min, args.y_max + 1e-6, args.coarse_step)
        yaws = np.deg2rad(args.coarse_yaws)
        candidates = [(float(x), float(y), float(w)) for x in xs for y in ys
                      for w in yaws]
        scored = []
        node.get_logger().info(
            f'多假设粗搜索：{len(candidates)} 个候选（全量扫描后取最优）')
        # 关键：不能"第一个收敛就接受"——ICP 在错误位置也会收敛（置信度偏低）。
        # 必须扫完全部候选，按 confidence 排序后再复验，取真正的全局最优。
        for (cx, cy, cyaw) in candidates:
            if not rclpy.ok():
                break
            conf, conv, _ = node.probe(cx, cy, cyaw, args.dwell)
            result['hypotheses'] += 1
            scored.append((conf, cx, cy, cyaw, conv))
            snap('multi_coarse', cx, cy, cyaw, conf, f'conv={int(conv)}')
        if scored:
            scored.sort(key=lambda e: -e[0])
            node.get_logger().info(
                '粗搜索完成，confidence 前 3：' +
                ', '.join('(%.2f,%.2f,yaw%.0f)=%.3f' %
                          (e[1], e[2], math.degrees(e[3]), e[0])
                          for e in scored[:3]))
            # 复验 top-N：重新注入并读稳态 confidence（排除首帧抖动）
            top = scored[:args.verify_top]
            verified = []
            for (conf0, cx, cy, cyaw, _conv) in top:
                conf, conv, _ = node.probe(cx, cy, cyaw, args.verify_dwell)
                result['hypotheses'] += 1
                # 收敛后多等一会，取稳态值
                if conv:
                    node.spin_for(2.0)
                    if node.confidence is not None:
                        conf = max(conf, node.confidence)
                verified.append((conf, cx, cy, cyaw, conv))
                snap('multi_verify', cx, cy, cyaw, conf, f'conv={int(conv)}')
                node.get_logger().info(
                    '复验候选 x=%.2f y=%.2f yaw=%.0f°: confidence=%.3f 收敛=%d'
                    % (cx, cy, math.degrees(cyaw), conf, int(conv)))
            verified.sort(key=lambda e: -e[0])
            best_conf, bx, by, byaw, bconv = verified[0]
            second = verified[1][0] if len(verified) > 1 else 0.0
            margin = best_conf - second
            result['best_conf'] = max(result['best_conf'], best_conf)
            node.get_logger().info(
                f'最优候选 confidence={best_conf:.3f}，次优={second:.3f}，'
                f'区分度={margin:.3f}（阈值 accept={args.accept_conf}, '
                f'margin={args.accept_margin}）')
            if bconv and best_conf >= args.accept_conf and \
                    margin >= args.accept_margin:
                # 把最优初值再注入一次，让定位节点稳定在该假设上
                node.probe(bx, by, byaw, 2.5)
                result['success'] = True
                result['best_pose'] = [bx, by, byaw]
                t_improve_done = time.time()
            else:
                solve_note = ('最优候选未达接受阈值' if best_conf <
                              args.accept_conf else '最优/次优区分度不足')
                node.get_logger().warn(f'判定重定位失败：{solve_note}')
                result['success'] = False
                result['fail_reason'] = solve_note

    # ---------- 模式 none：只观察，不做任何干预
    if args.mode == 'none':
        node.get_logger().info(
            f'不干预，观察默认初值能否收敛（最长 {args.duration}s）')
        t0 = time.time()
        while time.time() - t0 < args.duration and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.confidence is not None:
                result['best_conf'] = max(result['best_conf'], node.confidence)
            if node.localized is not None and node.localized_stamp >= t0 and \
                    time.time() - node.localized_stamp < 0.6:
                result['success'] = True
                t_improve_done = time.time()
                break
            if node.confidence is not None:
                snap('none_watch', conf=node.confidence)
        # 再等一小段，拿稳态 confidence
        node.spin_for(2.0)

    # ---------- 收敛后读取稳态误差
    if result['success']:
        node.spin_for(3.0)
    if node.localized is not None and node.gt is not None and \
            node.localized_stamp >= t_improve_done:
        lx, ly, lyaw = node.localized
        gx, gy, gyaw = node.gt
        result['err_xy'] = float(math.hypot(lx - gx, ly - gy))
        result['err_yaw'] = float(abs(wrap(lyaw - gyaw)))
        result['converged_pose'] = [lx, ly, lyaw]
        result['gt_pose'] = [gx, gy, gyaw]
    result['elapsed'] = time.time() - t_start
    snap('final', conf=node.confidence,
         note=f'success={int(result["success"])}')
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True, help='离线 PCD 全局地图')
    ap.add_argument('--mode', default='corr',
                    choices=['none', 'corr', 'multi', 'corr+multi', 'chamfer',
                             'chamfer+multi'])
    ap.add_argument('--resolution', type=float, default=0.10,
                    help='互相关用的栅格分辨率 (m)')
    ap.add_argument('--map-z-lo', type=float, default=0.10,
                    help='地图障碍高度带下界（默认与 pcd_to_nav2_map 一致，'
                         'FAST-LIO 的 camera_init 原点就在地面附近）')
    ap.add_argument('--map-z-hi', type=float, default=1.80,
                    help='地图障碍高度带上界')
    ap.add_argument('--scan-z-lo', type=float, default=0.10)
    ap.add_argument('--scan-z-hi', type=float, default=1.80)
    ap.add_argument('--auto-ground', action='store_true',
                    help='用 z 直方图众数估计地面并把它当作 0 高度（默认不用）')
    ap.add_argument('--yaw-step', type=float, default=15.0)
    ap.add_argument('--scan-frames', type=int, default=12)
    ap.add_argument('--scan-wait', type=float, default=25.0)
    ap.add_argument('--verify', type=float, default=12.0)
    ap.add_argument('--duration', type=float, default=90.0,
                    help='mode=none 的观察时长')
    ap.add_argument('--dwell', type=float, default=3.2)
    ap.add_argument('--coarse-step', type=float, default=2.0)
    ap.add_argument('--coarse-yaws', type=float, nargs='+',
                    default=[0.0, 90.0, 180.0, 270.0])
    ap.add_argument('--x-min', type=float, default=-4.5)
    ap.add_argument('--x-max', type=float, default=4.5)
    ap.add_argument('--y-min', type=float, default=-3.5)
    ap.add_argument('--y-max', type=float, default=3.5)
    ap.add_argument('--verify-top', type=int, default=3,
                    help='多假设：粗扫描后复验的候选个数（取 confidence 最高者）')
    ap.add_argument('--verify-dwell', type=float, default=3.5,
                    help='多假设：单个候选复验驻留秒数')
    ap.add_argument('--accept-conf', type=float, default=0.52,
                    help='多假设：判定重定位成功所需的最低 confidence')
    ap.add_argument('--accept-margin', type=float, default=0.02,
                    help='多假设：最优与次优 confidence 的最小区分度')
    ap.add_argument('--chamfer-step', type=float, default=1.0,
                    help='chamfer 模式：粗搜索的 x/y 步长（米）')
    ap.add_argument('--chamfer-yaw-step', type=float, default=15.0,
                    help='chamfer 模式：粗搜索的 yaw 步长（度）')
    ap.add_argument('--chamfer-top', type=int, default=6,
                    help='chamfer 模式：进入局部细化的粗候选个数')
    ap.add_argument('--chamfer-refine-step', type=float, default=0.25,
                    help='chamfer 模式：局部细化的 x/y 步长（米）')
    ap.add_argument('--chamfer-refine-yaw', type=float, default=20.0,
                    help='chamfer 模式：局部细化的 yaw 半径（度）')
    ap.add_argument('--chamfer-margin', type=float, default=0.005,
                    help='chamfer 模式：最优与次优的均值距离差（米），太小则判为不唯一')
    ap.add_argument('--out-csv', default='')
    ap.add_argument('--out-json', default='')
    ap.add_argument('--inject', default='',
                    help='实验开始先注入一个错误初值，格式 "x y yaw_deg"')
    ap.add_argument('--baseline-wait', type=float, default=0.0,
                    help='注入后先不干预观察这么多秒，记录默认策略能否自行收敛')
    args = ap.parse_args()

    rclpy.init()
    node = Relocalizer()

    # 预备地图栅格（只在 corr 模式用到，但提前算好便于统一日志）
    pts = read_pcd_xyz(args.map)
    gz, peak = ground_level(pts)
    if not args.auto_ground:
        # FAST-LIO 的 camera_init 原点就在地面附近（pcd_save 的 ground_filter_z
        # 已经把 z<-0.15 的地面点滤掉），所以默认直接按绝对高度取带。
        gz = 0.0
    args.map_ground = gz
    node.get_logger().info(
        f'地图: {args.map}  点数={len(pts)}  地面 z={gz:.3f}'
        f'（直方图众数 {ground_level(pts)[0]:.3f}，占比 {peak:.2f}）')
    occ, ox, oy, w, h = occupancy_grid(pts, args.map_z_lo, args.map_z_hi,
                                       args.resolution, ground=gz)
    args.map_occ = occ
    args.map_origin = (ox, oy)
    args.map_res = args.resolution
    node.get_logger().info(
        f'地图栅格 {w}x{h} @ {args.resolution}m，占据率 {100.0*occ.mean():.2f}%')

    # 在线点云的地面高度：以地图地面为参考（FAST-LIO 的 camera_init 与地图同源）
    args.scan_ground = gz

    t0 = time.time()
    while time.time() - t0 < args.scan_wait and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.scan_frames >= args.scan_frames and node.odom is not None:
            break

    result = run_bench(args, node)

    print('=' * 60)
    print(f'模式={result["mode"]}  成功={result["success"]}  '
          f'耗时={result["elapsed"]:.1f}s  假设数={result["hypotheses"]}  '
          f'最高 confidence={result["best_conf"]:.3f}')
    if result['err_xy'] is not None:
        print(f'定位误差: 位置={result["err_xy"]:.3f} m  '
              f'角度={math.degrees(result["err_yaw"]):.2f} deg')
        print(f'  估计位姿={["%.3f" % v for v in result["converged_pose"]]}')
        print(f'  真值位姿={["%.3f" % v for v in result["gt_pose"]]}')
    print('=' * 60)

    if args.out_csv:
        os.makedirs(os.path.dirname(args.out_csv), exist_ok=True)
        with open(args.out_csv, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'phase', 'x', 'y', 'yaw', 'confidence', 'note'])
            wr.writerows(result['csv_rows'])
        print(f'过程数据写入 {args.out_csv}')
    if args.out_json:
        os.makedirs(os.path.dirname(args.out_json), exist_ok=True)
        dump = {k: v for k, v in result.items() if k != 'csv_rows'}
        with open(args.out_json, 'w') as f:
            json.dump(dump, f, indent=2, ensure_ascii=False)

    node.destroy_node()
    rclpy.shutdown()
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
