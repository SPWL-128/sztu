#!/usr/bin/env python3
"""Static CoM / support-margin analysis for the Go2+Piper arm pose.

This is an offline tool: it parses the robot URDF, applies a leg stance and an
arm pose with forward kinematics, and reports the whole-body CoM together with
the quasi-static support margin for each possible swing leg.  It is used to
pick a tucked navigation arm pose before touching the gait controller.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
POLICY_ORDER = [
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
]


def _vec(text: str | None, default: tuple[float, ...]) -> np.ndarray:
    if not text:
        return np.asarray(default, dtype=float)
    return np.asarray([float(x) for x in text.split()], dtype=float)


def _rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _transform(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = _rpy(*rpy)
    out[:3, 3] = xyz
    return out


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / max(np.linalg.norm(axis), 1e-12)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    one = 1.0 - c
    rot = np.array([
        [c + x * x * one, x * y * one - z * s, x * z * one + y * s],
        [y * x * one + z * s, c + y * y * one, y * z * one - x * s],
        [z * x * one - y * s, z * y * one + x * s, c + z * z * one],
    ])
    out = np.eye(4)
    out[:3, :3] = rot
    return out


@dataclass
class Link:
    name: str
    mass: float = 0.0
    com: np.ndarray = field(default_factory=lambda: np.zeros(3))
    parent_joint: str | None = None


@dataclass
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


def parse_urdf(path: Path):
    root = ET.parse(path).getroot()
    links: dict[str, Link] = {}
    for elem in root.findall("link"):
        name = elem.attrib["name"]
        link = Link(name=name)
        inertial = elem.find("inertial")
        if inertial is not None:
            mass_elem = inertial.find("mass")
            if mass_elem is not None:
                link.mass = float(mass_elem.attrib.get("value", "0"))
            origin = inertial.find("origin")
            if origin is not None:
                link.com = _vec(origin.attrib.get("xyz"), (0, 0, 0))
        links[name] = link

    joints: dict[str, Joint] = {}
    child_joint: dict[str, str] = {}
    for elem in root.findall("joint"):
        name = elem.attrib["name"]
        kind = elem.attrib["type"]
        parent = elem.find("parent").attrib["link"]
        child = elem.find("child").attrib["link"]
        origin_elem = elem.find("origin")
        xyz = _vec(origin_elem.attrib.get("xyz") if origin_elem is not None else None,
                   (0, 0, 0))
        rpy = _vec(origin_elem.attrib.get("rpy") if origin_elem is not None else None,
                   (0, 0, 0))
        axis_elem = elem.find("axis")
        axis = _vec(axis_elem.attrib.get("xyz") if axis_elem is not None else None,
                    (1, 0, 0))
        limit = elem.find("limit")
        lower = float(limit.attrib.get("lower", "0")) if limit is not None else 0.0
        upper = float(limit.attrib.get("upper", "0")) if limit is not None else 0.0
        joint = Joint(name, kind, parent, child, _transform(xyz, rpy), axis,
                      lower, upper)
        joints[name] = joint
        child_joint[child] = name
        links[child].parent_joint = name

    root_link = next((n for n in links if n not in child_joint), "base")
    return links, joints, root_link


def forward_kinematics(links, joints, root_link, joint_values):
    poses: dict[str, np.ndarray] = {root_link: np.eye(4)}
    # Build child -> joint map with parent ordering via a DFS from the root.
    children: dict[str, list[Joint]] = {}
    for joint in joints.values():
        children.setdefault(joint.parent, []).append(joint)

    stack = [root_link]
    while stack:
        parent = stack.pop()
        for joint in children.get(parent, []):
            q = joint_values.get(joint.name, 0.0)
            motion = np.eye(4)
            if joint.kind in ("revolute", "continuous"):
                motion = _axis_rotation(joint.axis, q)
            elif joint.kind == "prismatic":
                motion = np.eye(4)
                motion[:3, 3] = joint.axis * q
            poses[joint.child] = poses[parent] @ joint.origin @ motion
            stack.append(joint.child)
    return poses


def _link_ancestors(links, joints, name):
    out = [name]
    while links[name].parent_joint is not None:
        name = joints[links[name].parent_joint].parent
        out.append(name)
    return out


def _signed_triangle_margin(tri: np.ndarray, point: np.ndarray) -> float:
    """Signed distance from point to the nearest edge of a CCW triangle."""
    area = 0.5 * np.cross(tri[1] - tri[0], tri[2] - tri[0])
    if area < 0:
        tri = tri[[0, 2, 1]]
    margins = []
    for i in range(3):
        u = tri[i]
        v = tri[(i + 1) % 3]
        edge = v - u
        cross = np.cross(edge, point - u)
        margins.append(float(cross / max(np.linalg.norm(edge), 1e-12)))
    return min(margins)


def compute_metrics(links, joints, root_link, leg_values, arm_values,
                    foot_shift=None):
    joint_values = dict(leg_values)
    joint_values.update({f"joint{i + 1}": float(v) for i, v in enumerate(arm_values)})
    poses = forward_kinematics(links, joints, root_link, joint_values)

    arm_names = {"piper_l_base"}
    arm_links = []
    for name, link in links.items():
        if link.mass <= 0:
            continue
        ancestors = _link_ancestors(links, joints, name)
        if "piper_l_base" in ancestors:
            arm_links.append(name)
    arm_set = set(arm_links)

    total_mass = 0.0
    total_moment = np.zeros(3)
    arm_mass = 0.0
    arm_moment = np.zeros(3)
    leg_mass = 0.0
    leg_moment = np.zeros(3)
    for name, link in links.items():
        if link.mass <= 0 or name not in poses:
            continue
        point = poses[name] @ np.r_[link.com, 1.0]
        total_mass += link.mass
        total_moment += link.mass * point[:3]
        if name in arm_set:
            arm_mass += link.mass
            arm_moment += link.mass * point[:3]
        else:
            leg_mass += link.mass
            leg_moment += link.mass * point[:3]
    com = total_moment / max(total_mass, 1e-9)
    arm_com = arm_moment / max(arm_mass, 1e-9)
    leg_com = leg_moment / max(leg_mass, 1e-9)

    feet = {}
    for leg in ("FL", "FR", "RL", "RR"):
        name = f"{leg}_foot"
        if name in poses:
            foot = poses[name][:2, 3].copy()
            if foot_shift:
                if leg in ("FL", "FR"):
                    foot[0] += foot_shift["front_x"]
                else:
                    foot[0] += foot_shift["rear_x"]
                foot[1] += foot_shift["y"] * (1.0 if leg in ("FL", "RL") else -1.0)
            feet[leg] = foot
    swing_margins = {}
    if len(feet) == 4:
        for omitted in feet:
            tri = np.stack([feet[k] for k in feet if k != omitted])
            swing_margins[omitted] = _signed_triangle_margin(tri, com[:2])
    support_margin = min(swing_margins.values()) if swing_margins else float("nan")
    support_centroid = np.mean(np.stack(list(feet.values())), axis=0)

    tcp = poses.get("Link7", poses.get("Link6", np.eye(4)))[:3, 3]
    return {
        "total_mass": float(total_mass),
        "com": com.tolist(),
        "com_xy_shift": float(np.hypot(com[0], com[1])),
        "com_shift_from_support": float(np.hypot(
            com[0] - support_centroid[0], com[1] - support_centroid[1])),
        "com_z": float(com[2]),
        "arm_mass": float(arm_mass),
        "arm_com": arm_com.tolist(),
        "leg_mass": float(leg_mass),
        "leg_com": leg_com.tolist(),
        "feet": {k: v.tolist() for k, v in feet.items()},
        "swing_margins": {k: float(v) for k, v in swing_margins.items()},
        "support_margin": float(support_margin),
        "tcp": tcp.tolist(),
    }


def candidate_poses():
    joint1 = (-2.6, -2.1, -1.5, -0.8, 0.0, 0.8, 1.5, 2.1)
    joint2 = (0.0, 0.5, 1.0, 1.5, 2.0, 2.5)
    joint3 = (-2.8, -2.2, -1.6, -1.0, -0.4)
    joint4 = (0.0, -0.8, 0.8, -1.5, 1.5)
    joint5 = (0.0, -0.6, 0.6, -1.1, 1.1)
    joint6 = (0.0, -1.0, 1.0, -1.8, 1.8)
    for a in joint1:
        for b in joint2:
            for c in joint3:
                for d in joint4:
                    for e in joint5:
                        for f in joint6:
                            yield [a, b, c, d, e, f]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", type=Path,
                        default=ROOT / "ros2_ws/src/go2_piper_description/urdf/go2_piper_ros2_gz.urdf")
    parser.add_argument("--wbc-config", type=Path, default=ROOT / "config/wbc.yaml")
    parser.add_argument("--out-dir", type=Path, default=None)
    parser.add_argument("--top", type=int, default=20)
    parser.add_argument("--no-search", action="store_true")
    parser.add_argument("--front-shift-x", type=float, default=0.0,
                        help="shift front feet in x for the support-margin check")
    parser.add_argument("--rear-shift-x", type=float, default=0.0,
                        help="shift rear feet in x for the support-margin check")
    parser.add_argument("--foot-y-shift", type=float, default=0.0,
                        help="widen the stance by this amount per side")
    parser.add_argument("--max-tcp-z", type=float, default=0.70)
    parser.add_argument("--max-com-z", type=float, default=0.08)
    args = parser.parse_args()

    foot_shift = {
        "front_x": args.front_shift_x,
        "rear_x": args.rear_shift_x,
        "y": args.foot_y_shift,
    }

    links, joints, root_link = parse_urdf(args.urdf)
    wbc = yaml.safe_load(args.wbc_config.read_text())["go2_piper_wbc"]["ros__parameters"]
    startup = [float(v) for v in wbc["startup_target"]]
    leg_values = {name: startup[i] for i, name in enumerate(POLICY_ORDER)}
    current_arm = startup[12:18]

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = args.out_dir or (ROOT / "evidence" / "m2_1_locomotion" / stamp)
    out_dir.mkdir(parents=True, exist_ok=True)

    baseline = compute_metrics(links, joints, root_link, leg_values, current_arm,
                               foot_shift=foot_shift)
    print("current arm pose:", [round(v, 3) for v in current_arm])
    print(f"  total mass {baseline['total_mass']:.3f} kg, arm {baseline['arm_mass']:.3f} kg")
    print(f"  CoM base xyz {np.round(baseline['com'], 4).tolist()}")
    print(f"  CoM XY shift {baseline['com_xy_shift']:.4f} m, "
          f"z {baseline['com_z']:.4f} m")
    print(f"  swing margins { {k: round(v, 4) for k, v in baseline['swing_margins'].items()} }")
    print(f"  min swing margin {baseline['support_margin']:.4f} m")
    print(f"  TCP {np.round(baseline['tcp'], 4).tolist()}")

    rows = []
    if not args.no_search:
        for arm in candidate_poses():
            metrics = compute_metrics(links, joints, root_link, leg_values, arm,
                                      foot_shift=foot_shift)
            # Keep the arm above the base, below the head height, and compact.
            tcp = metrics["tcp"]
            if tcp[2] < 0.05 or tcp[2] > args.max_tcp_z:
                continue
            if metrics["com_z"] < 0.02 or metrics["com_z"] > args.max_com_z:
                continue
            if abs(tcp[0]) > 0.55 or abs(tcp[1]) > 0.45:
                continue
            score = (metrics["support_margin"]
                     - 0.25 * metrics["com_xy_shift"]
                     - 2.0 * max(0.0, metrics["com_z"] - 0.0611))
            rows.append({
                "arm_pose": arm,
                "score": round(float(score), 5),
                **{k: metrics[k] for k in (
                    "com_xy_shift", "com_shift_from_support", "com_z",
                    "support_margin", "tcp", "swing_margins", "com",
                    "arm_com", "leg_com")},
            })
        rows.sort(key=lambda r: (-r["score"], r["com_xy_shift"]))
        print("\ntop candidates:")
        header = f"{'score':>8} {'margin':>8} {'comXY':>7} {'comZ':>6}  arm pose"
        print(header)
        print("-" * len(header))
        for row in rows[:args.top]:
            pose = " ".join(f"{v:+.2f}" for v in row["arm_pose"])
            print(f"{row['score']:8.4f} {row['support_margin']:8.4f} "
                  f"{row['com_xy_shift']:7.4f} {row['com_z']:6.3f}  [{pose}]")

    payload = {
        "schema_version": 1,
        "urdf": str(args.urdf),
        "leg_pose": startup[:12],
        "foot_shift": foot_shift,
        "current_arm_pose": current_arm,
        "baseline": baseline,
        "candidates": rows[:max(args.top, 50)],
    }
    (out_dir / "com_analysis.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n")
    with (out_dir / "com_analysis.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["rank", "score", "support_margin", "com_xy_shift",
                         "com_z", "tcp_x", "tcp_y", "tcp_z",
                         "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"])
        for rank, row in enumerate(rows, 1):
            writer.writerow([rank, row["score"], row["support_margin"],
                             row["com_xy_shift"], row["com_z"], *row["tcp"],
                             *row["arm_pose"]])
    print(f"\nwritten: {out_dir / 'com_analysis.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
