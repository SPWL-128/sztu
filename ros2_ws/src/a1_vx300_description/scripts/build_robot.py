#!/usr/bin/env python3
"""Compose A1 + ViperX-300 + D435i + MID-360 into one namespaced Gazebo model.

The vendored A1 and ViperX descriptions are intentionally kept as upstream
files.  This script only performs the exp6 composition:

* A1 ``trunk`` becomes the URDF root ``base``; the dummy upstream ``base`` link
  and the ``floating_base`` fixed joint are removed.
* ViperX link names lose the ``vx300/`` prefix; its base link becomes
  ``arm_base_link`` and is fixed to ``base``.
* A D435i is mounted eye-in-hand on the tool flange (``ee_arm_link``).
* A MID-360 is mounted front-top on ``base``.
* exp6 Gazebo sensors, ros2_control interfaces and the truth odometry plugins
  are added.  No base stabilizer / force assist plugin is added.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
A1_URDF = PACKAGE_ROOT / "vendor" / "a1" / "urdf" / "a1.urdf"
VX_URDF = PACKAGE_ROOT / "vendor" / "vx300" / "urdf" / "vx300.urdf"
STARTUP_POSE = PACKAGE_ROOT / "config" / "startup_pose.json"
CONTROLLERS = PACKAGE_ROOT / "config" / "controllers.yaml"

LEG_JOINTS = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
ARM_JOINTS = [
    "waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate", "gripper",
]
FINGER_JOINTS = ["left_finger", "right_finger"]
ARM_LINKS = {
    "arm_base_link", "shoulder_link", "upper_arm_link", "forearm_link",
    "wrist_link", "gripper_link", "ee_arm_link", "gripper_prop_link",
    "gripper_bar_link", "fingers_link", "left_finger_link",
    "right_finger_link", "ee_gripper_link",
}
PAYLOAD_COLLISION_LINKS = ARM_LINKS | {
    "d435_camera_link", "mid360_base_link", "livox_frame", "livox_imu_frame",
}
# M4 restores collision on the arm structure so the arm cannot pass through
# the table.  The gripper/finger links stay collision-free: the 8 cm cube is
# wider than the 7.2 cm finger opening, and the grasp uses a runtime attach.
ARM_STRUCTURE_COLLISION_LINKS = {
    "arm_base_link", "shoulder_link", "upper_arm_link", "forearm_link",
    "wrist_link",
}

ARM_MOUNT_XYZ = "0.02 0 0.057"

# exp4.2 bare-A1 training URDF link masses.  The RL policy has no mass
# adaptation, so the demo plant must match these values.
BARE_A1_LEG_MASS = {
    "hip": 0.595,
    "thigh": 0.888,
    "calf": 0.151,
    "foot": 0.06,
}
SENSOR_VIRTUAL_MASS = 0.001

# Eye-in-hand: centred on the tool flange, above the gripper axis so the
# fingers do not occlude the view.  The lens looks along the tool +x.
CAMERA_MOUNT_PARENT = "ee_arm_link"
CAMERA_MOUNT_XYZ = "0.0 0.0 0.05"
LIDAR_MOUNT_XYZ = "-0.10 0 0.11"

A1_MESH_PREFIX = "package://a1_description/meshes/"
EXP6_A1_MESH = "package://a1_vx300_description/vendor/a1/meshes/"
VX_MESH_PREFIX = "package://interbotix_xsarm_descriptions/meshes/"
EXP6_VX_MESH = "package://a1_vx300_description/vendor/vx300/meshes/"


def _remove_children(root: ET.Element, tag: str) -> None:
    for child in list(root.findall(tag)):
        root.remove(child)


def _load_a1() -> ET.ElementTree:
    tree = ET.parse(A1_URDF)
    root = tree.getroot()
    _remove_children(root, "gazebo")
    _remove_children(root, "transmission")

    for link in list(root.findall("link")):
        if link.get("name") == "base":
            root.remove(link)
    for joint in list(root.findall("joint")):
        if joint.get("name") == "floating_base":
            root.remove(joint)

    for link in root.findall("link"):
        if link.get("name") == "trunk":
            link.set("name", "base")
    for joint in root.findall("joint"):
        for ref in ("parent", "child"):
            node = joint.find(ref)
            if node is not None and node.get("link") == "trunk":
                node.set("link", "base")
        if joint.get("name") in LEG_JOINTS:
            dynamics = joint.find("dynamics")
            if dynamics is None:
                dynamics = ET.SubElement(joint, "dynamics")
            dynamics.set("damping", "0.01")
            dynamics.set("friction", "0.2")

    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith(A1_MESH_PREFIX):
            mesh.set("filename", filename.replace(A1_MESH_PREFIX, EXP6_A1_MESH))
    return tree


def _load_vx300() -> ET.ElementTree:
    tree = ET.parse(VX_URDF)
    root = tree.getroot()
    _remove_children(root, "gazebo")
    _remove_children(root, "transmission")

    for link in root.findall("link"):
        name = link.get("name", "")
        if name.startswith("vx300/"):
            name = name[len("vx300/"):]
        if name == "base_link":
            name = "arm_base_link"
        link.set("name", name)

    for joint in root.findall("joint"):
        for ref in ("parent", "child"):
            node = joint.find(ref)
            if node is None:
                continue
            name = node.get("link", "")
            if name.startswith("vx300/"):
                name = name[len("vx300/"):]
            if name == "base_link":
                name = "arm_base_link"
            node.set("link", name)
        for mimic in list(joint.findall("mimic")):
            joint.remove(mimic)
        if joint.get("name") == "gripper":
            joint.set("type", "revolute")
            limit = joint.find("limit")
            if limit is None:
                limit = ET.SubElement(joint, "limit")
            limit.set("lower", "-3.14159265")
            limit.set("upper", "3.14159265")
            limit.set("effort", limit.get("effort", "1"))
            limit.set("velocity", limit.get("velocity", "3.14159265"))

    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith(VX_MESH_PREFIX):
            mesh.set("filename", filename.replace(VX_MESH_PREFIX, EXP6_VX_MESH))
    for texture in root.iter("texture"):
        filename = texture.get("filename", "")
        if filename.startswith(VX_MESH_PREFIX):
            texture.set("filename", filename.replace(VX_MESH_PREFIX, EXP6_VX_MESH))
    return tree


def _append_children(dst: ET.Element, src: ET.Element) -> None:
    for child in list(src):
        dst.append(child)


def _add_fixed_joint(root: ET.Element, name: str, parent: str, child: str,
                     xyz: str, rpy: str = "0 0 0") -> None:
    joint = ET.SubElement(root, "joint", {"name": name, "type": "fixed"})
    ET.SubElement(joint, "origin", {"xyz": xyz, "rpy": rpy})
    ET.SubElement(joint, "parent", {"link": parent})
    ET.SubElement(joint, "child", {"link": child})


def _add_dummy_inertial(link: ET.Element) -> None:
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass", {"value": "0.001"})
    ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(inertial, "inertia", {
        "ixx": "1e-7", "ixy": "0", "ixz": "0",
        "iyy": "1e-7", "iyz": "0", "izz": "1e-7",
    })


def _add_d435i(root: ET.Element, frame_prefix: str, namespace: str) -> None:
    link = ET.SubElement(root, "link", {"name": "d435_camera_link"})
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass", {"value": "0.072"})
    ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(inertial, "inertia", {
        "ixx": "0.003881243", "ixy": "0", "ixz": "0",
        "iyy": "0.000498940", "iyz": "0", "izz": "0.003879257",
    })
    collision = ET.SubElement(link, "collision")
    ET.SubElement(collision, "origin", {"xyz": "0.0149 0 0.0125", "rpy": "0 0 0"})
    geometry = ET.SubElement(collision, "geometry")
    ET.SubElement(geometry, "box", {"size": "0.02505 0.090 0.025"})
    visual = ET.SubElement(link, "visual")
    ET.SubElement(visual, "origin", {
        "xyz": "0.0106 0 0", "rpy": "1.5707963 0 1.5707963"})
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(geometry, "mesh", {
        "filename": "package://a1_vx300_description/vendor/d435i/meshes/d435.dae",
        "scale": "1 1 1",
    })

    _add_fixed_joint(root, "d435_mount_joint", CAMERA_MOUNT_PARENT,
                     "d435_camera_link", CAMERA_MOUNT_XYZ)
    _add_fixed_joint(root, "d435_color_optical_joint", "d435_camera_link",
                     "d435_color_optical_frame", "0 0 0",
                     "-1.5707963 0 -1.5707963")
    ET.SubElement(root, "link", {"name": "d435_color_optical_frame"})

    gazebo = ET.SubElement(root, "gazebo", {"reference": "d435_camera_link"})
    sensor = ET.SubElement(gazebo, "sensor", {
        "name": "d435_depth", "type": "depth"})
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "30"
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = "1.211"
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = "640"
    ET.SubElement(image, "height").text = "480"
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = "0.2"
    ET.SubElement(clip, "far").text = "5.0"
    plugin = ET.SubElement(sensor, "plugin", {
        "name": "d435_ros", "filename": "libgazebo_ros_camera.so"})
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace
    ET.SubElement(plugin, "camera_name").text = "camera"
    ET.SubElement(plugin, "frame_name").text = frame_prefix + "d435_color_optical_frame"
    ET.SubElement(plugin, "min_depth").text = "0.2"
    ET.SubElement(plugin, "max_depth").text = "5.0"


def _add_livox(root: ET.Element, frame_prefix: str, namespace: str) -> None:
    link = ET.SubElement(root, "link", {"name": "mid360_base_link"})
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass", {"value": "0.265"})
    ET.SubElement(inertial, "origin", {"xyz": "0 0 0.030", "rpy": "0 0 0"})
    ET.SubElement(inertial, "inertia", {
        "ixx": "0.00010", "ixy": "0", "ixz": "0",
        "iyy": "0.00010", "iyz": "0", "izz": "0.00010",
    })
    visual = ET.SubElement(link, "visual")
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(geometry, "mesh", {
        "filename": "package://livox_laser_simulation/meshes/livox_mid360_gazebo.dae",
    })
    collision = ET.SubElement(link, "collision")
    geometry = ET.SubElement(collision, "geometry")
    ET.SubElement(geometry, "box", {"size": "0.065 0.065 0.060"})

    _add_fixed_joint(root, "mid360_mount_joint", "base", "mid360_base_link",
                     LIDAR_MOUNT_XYZ, "0 0 0")
    _add_fixed_joint(root, "mid360_scan_joint", "mid360_base_link",
                     "livox_frame", "-0.012 0 0.047")
    livox_link = ET.SubElement(root, "link", {"name": "livox_frame"})
    _add_dummy_inertial(livox_link)
    _add_fixed_joint(root, "mid360_imu_joint", "livox_frame",
                     "livox_imu_frame", "0.011 0.02329 -0.04412")
    imu_link = ET.SubElement(root, "link", {"name": "livox_imu_frame"})
    _add_dummy_inertial(imu_link)

    gazebo = ET.SubElement(root, "gazebo", {"reference": "livox_frame"})

    def add_mid360_ray(parent: ET.Element) -> ET.Element:
        ray = ET.SubElement(parent, "ray")
        scan = ET.SubElement(ray, "scan")
        horizontal = ET.SubElement(scan, "horizontal")
        ET.SubElement(horizontal, "samples").text = "1"
        ET.SubElement(horizontal, "resolution").text = "1"
        ET.SubElement(horizontal, "min_angle").text = "0"
        ET.SubElement(horizontal, "max_angle").text = "0"
        ray_range = ET.SubElement(ray, "range")
        ET.SubElement(ray_range, "min").text = "0.1"
        ET.SubElement(ray_range, "max").text = "70.0"
        ET.SubElement(ray_range, "resolution").text = "0.002"
        noise = ET.SubElement(ray, "noise")
        ET.SubElement(noise, "type").text = "gaussian"
        ET.SubElement(noise, "mean").text = "0.0"
        ET.SubElement(noise, "stddev").text = "0.0"
        return ray

    sensor = ET.SubElement(gazebo, "sensor", {
        "name": "livox_lidar", "type": "ray"})
    ET.SubElement(sensor, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "visualize").text = "false"
    ET.SubElement(sensor, "update_rate").text = "200"
    add_mid360_ray(sensor)
    plugin = ET.SubElement(sensor, "plugin", {
        "name": "gazebo_ros_lidar", "filename": "liblivox_laser_simulation.so"})
    add_mid360_ray(plugin)
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace
    ET.SubElement(ros, "remapping").text = "~/out:=livox/lidar"
    ET.SubElement(plugin, "frame_name").text = frame_prefix + "livox_frame"
    ET.SubElement(plugin, "point_rate").text = "200000"
    ET.SubElement(plugin, "publish_rate").text = "10"
    ET.SubElement(plugin, "downsample").text = "1"
    ET.SubElement(plugin, "noise_stddev").text = "0.02"
    ET.SubElement(plugin, "csv_file_name").text = (
        "package://livox_laser_simulation/scan_mode/mid360.csv")

    gazebo = ET.SubElement(root, "gazebo", {"reference": "livox_imu_frame"})
    sensor = ET.SubElement(gazebo, "sensor", {
        "name": "livox_imu", "type": "imu"})
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "200"
    plugin = ET.SubElement(sensor, "plugin", {
        "name": "livox_imu_ros", "filename": "libgazebo_ros_imu_sensor.so"})
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace
    ET.SubElement(ros, "remapping").text = "~/out:=livox/imu"
    ET.SubElement(plugin, "frame_name").text = frame_prefix + "livox_imu_frame"
    ET.SubElement(plugin, "initial_orientation_as_reference").text = "false"


def _add_base_imu(root: ET.Element, frame_prefix: str, namespace: str) -> None:
    gazebo = ET.SubElement(root, "gazebo", {"reference": "imu_link"})
    sensor = ET.SubElement(gazebo, "sensor", {
        "name": "base_imu", "type": "imu"})
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "200"
    plugin = ET.SubElement(sensor, "plugin", {
        "name": "imu_ros", "filename": "libgazebo_ros_imu_sensor.so"})
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace
    ET.SubElement(ros, "remapping").text = "~/out:=imu/data"
    ET.SubElement(plugin, "frame_name").text = frame_prefix + "imu_link"
    ET.SubElement(plugin, "initial_orientation_as_reference").text = "false"


def _add_foot_contacts(root: ET.Element) -> None:
    for leg in ("FL", "FR", "RL", "RR"):
        gazebo = ET.SubElement(root, "gazebo", {"reference": f"{leg}_foot"})
        for tag, value in (
                ("mu1", "0.6"), ("mu2", "0.6"), ("kp", "1e6"),
                ("kd", "1.0")):
            ET.SubElement(gazebo, tag).text = value


def _add_ros2_control(root: ET.Element, controllers_path: Path,
                      namespace: str, leg_interface: str) -> None:
    control = ET.SubElement(root, "ros2_control", {
        "name": "A1ViperXSystem", "type": "system"})
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "gazebo_ros2_control/GazeboSystem"
    present = {joint.get("name") for joint in root.findall("joint")}
    interfaces = (
        [(name, leg_interface) for name in LEG_JOINTS if name in present]
        + [(name, "position") for name in ARM_JOINTS if name in present]
        + [(name, "position") for name in FINGER_JOINTS if name in present]
    )
    for name, command in interfaces:
        joint = ET.SubElement(control, "joint", {"name": name})
        ET.SubElement(joint, "command_interface", {"name": command})
        for state in ("position", "velocity"):
            ET.SubElement(joint, "state_interface", {"name": state})
        if name in LEG_JOINTS:
            ET.SubElement(joint, "state_interface", {"name": "effort"})

    gazebo = ET.SubElement(root, "gazebo")
    plugin = ET.SubElement(gazebo, "plugin", {
        "name": "gazebo_ros2_control",
        "filename": "libgazebo_ros2_control.so",
    })
    ET.SubElement(plugin, "parameters").text = str(controllers_path)
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace


def _add_attach_plugin(root: ET.Element, namespace: str) -> None:
    gazebo = ET.SubElement(root, "gazebo")
    plugin = ET.SubElement(gazebo, "plugin", {
        "name": "exp6_attach",
        "filename": "libexp6_attach_plugin.so",
    })
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = namespace
    # gz sdf -p lumps the fixed-joint chain (ee_arm/gripper_bar/fingers) into
    # gripper_link, so that is the link that exists in the generated SDF.
    ET.SubElement(plugin, "parent_link").text = "gripper_link"
    ET.SubElement(plugin, "target_link").text = "body"


def _add_truth_odom(root: ET.Element, namespace: str) -> None:
    for plugin_name, topic in (
            ("ground_truth_odom", "odom_ground_truth"),
            ("odom_world", "odom_world")):
        gazebo = ET.SubElement(root, "gazebo")
        plugin = ET.SubElement(gazebo, "plugin", {
            "name": plugin_name, "filename": "libgazebo_ros_p3d.so"})
        ros = ET.SubElement(plugin, "ros")
        ET.SubElement(ros, "namespace").text = namespace
        ET.SubElement(ros, "remapping").text = f"odom:={topic}"
        ET.SubElement(plugin, "body_name").text = "base"
        ET.SubElement(plugin, "frame_name").text = "world"
        ET.SubElement(plugin, "update_rate").text = "100"
        ET.SubElement(plugin, "xyz_offset").text = "0 0 0"
        ET.SubElement(plugin, "rpy_offset").text = "0 0 0"


def _set_link_mass(link: ET.Element, target_mass: float) -> None:
    inertial = link.find("inertial")
    if inertial is None:
        return
    mass = inertial.find("mass")
    if mass is None:
        return
    current = float(mass.get("value", "0"))
    if current <= 0.0:
        return
    scale = target_mass / current
    mass.set("value", str(target_mass))
    inertia = inertial.find("inertia")
    if inertia is not None:
        for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
            inertia.set(key, str(float(inertia.get(key, "0")) * scale))


def _match_bare_a1_mass(root: ET.Element) -> None:
    """Match the exp4.2 bare-A1 leg mass the RL policy was trained on.

    exp6's vendored A1 legs are ~0.96 kg heavier than the training URDF.  The
    sensors keep their real mass (0.339 kg): shrinking them to 0.001 kg made
    the MID-360 link physically unstable and FAST-LIO lost all points.
    """
    for link in root.findall("link"):
        name = link.get("name", "")
        for leg in ("FL", "FR", "RL", "RR"):
            prefix = leg + "_"
            if name.startswith(prefix):
                kind = name[len(prefix):]
                if kind in BARE_A1_LEG_MASS:
                    _set_link_mass(link, BARE_A1_LEG_MASS[kind])
                break


def _scale_arm_mass(root: ET.Element, scale: float) -> None:
    if abs(scale - 1.0) < 1e-9:
        return
    for link in root.findall("link"):
        if link.get("name") not in ARM_LINKS:
            continue
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass = inertial.find("mass")
        if mass is not None:
            mass.set("value", str(float(mass.get("value", "0")) * scale))
        inertia = inertial.find("inertia")
        if inertia is not None:
            for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                inertia.set(key, str(float(inertia.get(key, "0")) * scale))


def _virtualize_arm(root: ET.Element) -> None:
    """Disable arm gravity/self-collision; joints stay position-controlled.

    The arm is a pure kinematic payload for the demo: its links must not load
    the balance QP or the contact solver.  Keeping the inertial (0.01x mass)
    avoids the small end-effector jitter seen with a zero mass in M3-2.
    """
    existing = {
        node.get("reference")
        for node in root.findall("gazebo")
        if node.get("reference")
    }
    for name in sorted(ARM_LINKS):
        if name in existing:
            continue
        gazebo = ET.SubElement(root, "gazebo", {"reference": name})
        ET.SubElement(gazebo, "gravity").text = "false"
        ET.SubElement(gazebo, "selfCollide").text = "false"


def _write_controllers(out: Path, namespace: str,
                       robot_description: str = "") -> Path:
    template = yaml.safe_load(CONTROLLERS.read_text(encoding="utf-8"))
    ns = "/" + namespace.strip("/")
    per_robot = {
        f"{ns}/controller_manager": {
            "ros__parameters": template["controller_manager"]["ros__parameters"],
        },
    }
    for name, params in template.items():
        if name == "controller_manager":
            continue
        ros_params = dict(params["ros__parameters"])
        if robot_description and "joint" in ros_params:
            ros_params["robot_description"] = robot_description
        per_robot[f"{ns}/{name}"] = {"ros__parameters": ros_params}
    path = out.with_suffix(".controllers.yaml")
    path.write_text(yaml.safe_dump(per_robot, sort_keys=False), encoding="utf-8")
    return path


def _validate_startup_pose(path: Path) -> dict[str, float]:
    pose = {
        str(name): float(value)
        for name, value in json.loads(
            path.read_text(encoding="utf-8")).items()
    }
    missing = [
        name for name in LEG_JOINTS + ARM_JOINTS + FINGER_JOINTS
        if name not in pose
    ]
    if missing:
        raise ValueError("startup pose is missing joints: " + ", ".join(missing))
    return pose


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--entity", required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--frame-prefix", default="")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--arm-mass-scale", type=float, default=1.0)
    parser.add_argument("--startup-pose", type=Path, default=STARTUP_POSE)
    parser.add_argument(
        "--profile",
        choices=["a1_only", "demo"],
        default="demo")
    parser.add_argument(
        "--leg-interface", choices=["effort", "position"], default="effort")
    parser.add_argument(
        "--with-attach", action="store_true",
        help="load the runtime fixed-joint attach plugin (M4 grasp)")
    parser.add_argument(
        "--with-arm-collision", action="store_true",
        help="keep collision on the arm structure links (M4 table clearance)")
    parser.add_argument(
        "--virtualize-arm", action="store_true",
        help="disable arm gravity/self-collision for bare-A1 walking dynamics")
    parser.add_argument(
        "--match-bare-a1", action="store_true",
        help="match exp4.2 bare-A1 link masses and virtualize sensor mass")
    args = parser.parse_args()

    if not A1_URDF.is_file() or not VX_URDF.is_file():
        raise SystemExit("vendored A1/ViperX URDF is missing")
    pose = _validate_startup_pose(args.startup_pose)

    a1_tree = _load_a1()
    root = a1_tree.getroot()
    root.set("name", "a1_vx300")

    vx_tree = _load_vx300()
    if args.profile != "a1_only":
        _append_children(root, vx_tree.getroot())
        _add_fixed_joint(root, "arm_mount_joint", "base", "arm_base_link",
                         ARM_MOUNT_XYZ)
    namespace = "/" + args.namespace.strip("/")
    if args.profile != "a1_only":
        _add_d435i(root, args.frame_prefix, namespace)
        _add_livox(root, args.frame_prefix, namespace)
    _add_base_imu(root, args.frame_prefix, namespace)
    if args.match_bare_a1:
        _match_bare_a1_mass(root)
    _add_foot_contacts(root)
    _add_truth_odom(root, "/" + args.namespace.strip("/"))
    if args.with_attach and args.profile != "a1_only":
        _add_attach_plugin(root, namespace)
    if args.profile != "a1_only":
        _scale_arm_mass(root, args.arm_mass_scale)
        if args.virtualize_arm:
            _virtualize_arm(root)
    # M1/M2 gait tuning: the arm and sensor payload contribute mass/visuals but
    # their collision volumes are not needed on the flat-floor walking path.
    # M4 keeps the arm structure collision so the table is a physical obstacle.
    stripped_links = PAYLOAD_COLLISION_LINKS
    if args.with_arm_collision:
        stripped_links = stripped_links - ARM_STRUCTURE_COLLISION_LINKS
    for link in root.findall("link"):
        if link.get("name") not in stripped_links:
            continue
        for collision in list(link.findall("collision")):
            link.remove(collision)

    if hasattr(ET, "indent"):
        ET.indent(a1_tree, space="  ")
    # The controller YAML carries the composed URDF (before ros2_control) as
    # robot_description for unitree_legged_control's joint-limit lookup.
    robot_description = ET.tostring(root, encoding="unicode")
    controllers_path = _write_controllers(
        args.out, args.namespace, robot_description)
    _add_ros2_control(
        root, controllers_path, "/" + args.namespace.strip("/"),
        args.leg_interface)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    urdf_path = args.out.with_suffix(".urdf")
    a1_tree.write(urdf_path, encoding="unicode", xml_declaration=False)
    print(f"wrote {urdf_path} and {controllers_path}")

    command = [
        sys.executable,
        str(PACKAGE_ROOT / "scripts" / "generate_sdf.py"),
        "--input", str(urdf_path),
        "--output", str(args.out),
        "--startup", str(args.startup_pose),
        "--controllers", str(controllers_path),
        "--namespace", "/" + args.namespace.strip("/"),
        "--entity", args.entity,
    ]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stdout)
        sys.stderr.write(result.stderr)
        return result.returncode
    print(result.stdout.strip())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
