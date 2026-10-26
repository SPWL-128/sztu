#!/usr/bin/env python3
"""Generate one namespaced Go2+Piper SDF for a single robot.

The vendored description package builds the full model (sensors, grasp, base
assist).  M1 only needs ``gazebo_ros2_control`` plus visual/collision geometry,
so this script removes the other plugins and sensors after generation.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def run(command: list[str]) -> None:
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stdout)
        sys.stderr.write(result.stderr)
        raise SystemExit(result.returncode)


ARM_LINKS = {
    "piper_l_base", "end_effector",
    *{f"Link{i}" for i in range(1, 9)},
}


def _scale_arm_mass(urdf_path: Path, scale: float) -> None:
    """Scale only the Piper arm mass/inertia for the M2.2 demo model.

    Geometry, collision, joint limits and IK are untouched.  This is a
    simulation-only load simplification so CHAMP can be evaluated near the
    bare-Go2 mass; it is not a claim about the real Piper payload.
    """
    if scale <= 0.0:
        raise ValueError("arm mass scale must be positive")
    tree = ET.parse(urdf_path)
    root = tree.getroot()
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
    ET.indent(tree, space="  ")
    urdf_path.write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


LEG_JOINTS = [
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
]


def _set_leg_command_interface(urdf_path: Path, interface: str) -> None:
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    for joint in root.findall("./ros2_control/joint"):
        if joint.get("name") not in LEG_JOINTS:
            continue
        for command in joint.findall("command_interface"):
            command.set("name", interface)
    ET.indent(tree, space="  ")
    urdf_path.write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


def _apply_poc_foot_contacts(urdf_path: Path) -> None:
    """Use the CHAMP PoC foot contact tuning on the M2.2 model."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    for leg in ("FL", "FR", "RL", "RR"):
        for gazebo in root.findall("gazebo"):
            if gazebo.get("reference") != f"{leg}_foot":
                continue
            for child in list(gazebo):
                gazebo.remove(child)
            for tag, value in (
                    ("mu1", "1.2"), ("mu2", "1.2"), ("kp", "1e7"),
                    ("kd", "100"), ("minDepth", "0.01")):
                element = ET.SubElement(gazebo, tag)
                element.text = value
    ET.indent(tree, space="  ")
    urdf_path.write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--entity", required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--frame-prefix", default="")
    parser.add_argument("--controllers", required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--target-model", default="target_cube")
    parser.add_argument("--target-z", type=float, default=0.305)
    parser.add_argument("--profile", choices=["m1", "m2", "m2_2"], default="m1")
    parser.add_argument(
        "--leg-interface", choices=["effort", "position"], default="effort")
    args = parser.parse_args()

    arm_mass_scale = 1.0
    locomotion_path = (
        Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        / "config" / "locomotion.yaml")
    if locomotion_path.is_file():
        locomotion_cfg = yaml.safe_load(
            locomotion_path.read_text(encoding="utf-8"))
        arm_mass_scale = float(
            locomotion_cfg.get("arm", {}).get("mass_scale", 1.0))

    description = Path(get_package_share_directory("go2_piper_description"))
    wbc = Path(get_package_share_directory("go2_piper_wbc"))
    scripts = description / "scripts"
    input_urdf = description / "legacy" / "urdf" / "go2_piper.urdf"
    startup_pose = description / "config" / "startup_pose.json"
    if args.profile == "m2_2":
        contract = wbc / "config" / "policy_contract_champ.yaml"
    else:
        contract = wbc / "config" / "policy_contract.yaml"

    args.out.parent.mkdir(parents=True, exist_ok=True)
    # Keep the URDF next to the SDF: robot_state_publisher needs it for the
    # gazebo_ros2_control plugin's robot_description lookup.
    tmp_urdf = args.out.with_suffix(".urdf")
    tmp_sdf = args.out.with_suffix(".raw.sdf")

    # The controller_manager runs under /robotN, so a parameter file keyed by
    # the short node name would not match.  Rewrite the vendored template with
    # fully qualified keys for this robot.
    template = yaml.safe_load(Path(args.controllers).read_text(encoding="utf-8"))
    if args.profile == "m2_2" and "go2_piper_pd_controller" in template:
        template["go2_piper_pd_controller"]["ros__parameters"][
            "contract_path"] = str(contract)
    ns = "/" + args.namespace.strip("/")
    controllers_yaml = args.out.with_suffix(".controllers.yaml")
    per_robot = {
        f"{ns}/controller_manager": {
            "ros__parameters": template["controller_manager"]["ros__parameters"],
        },
    }
    for name, params in template.items():
        if name == "controller_manager":
            continue
        per_robot[f"{ns}/{name}"] = {
            "ros__parameters": params["ros__parameters"]}
    controllers_yaml.write_text(
        yaml.safe_dump(per_robot, sort_keys=False), encoding="utf-8")

    run([
        sys.executable, str(scripts / "convert_legacy_urdf.py"),
        "--input", str(input_urdf),
        "--output", str(tmp_urdf),
        "--controllers", str(controllers_yaml),
        "--contract", str(contract),
        "--startup-pose", str(startup_pose),
        "--namespace", args.namespace,
        "--frame-prefix", args.frame_prefix,
        "--target-model", args.target_model,
        "--target-z", str(args.target_z),
    ])
    if args.profile == "m2_2":
        if abs(arm_mass_scale - 1.0) > 1e-9:
            _scale_arm_mass(tmp_urdf, arm_mass_scale)
        _apply_poc_foot_contacts(tmp_urdf)
    if args.leg_interface == "position":
        _set_leg_command_interface(tmp_urdf, "position")
    run([
        sys.executable, str(scripts / "generate_sdf.py"),
        "--input", str(tmp_urdf),
        "--output", str(tmp_sdf),
        "--pose", str(startup_pose),
    ])

    tree = ET.parse(tmp_sdf)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        raise RuntimeError("generated SDF has no <model>")
    model.set("name", args.entity)
    static = model.find("static")
    if static is None:
        static = ET.SubElement(model, "static")
    static.text = "false"

    keep_plugins = {"gazebo_ros2_control", "ground_truth_odom"}
    if args.profile == "m2":
        keep_plugins.update({
            "odom_world", "go2_piper_planar_force_assist"})
    elif args.profile == "m2_2":
        keep_plugins.add("odom_world")
    for model_element in root.findall("model"):
        for plugin in list(model_element.findall("plugin")):
            if plugin.get("name") not in keep_plugins:
                model_element.remove(plugin)
    for gazebo in root.findall(".//gazebo"):
        for plugin in list(gazebo.findall("plugin")):
            if plugin.get("name") not in keep_plugins:
                gazebo.remove(plugin)
    if args.profile == "m1":
        for parent in list(root.iter()):
            for sensor in list(parent.findall("sensor")):
                parent.remove(sensor)

    ET.indent(root, space="  ")
    args.out.write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    try:
        tmp_sdf.unlink()
    except FileNotFoundError:
        pass
    print(f"wrote {args.out} and {tmp_urdf} ({args.entity}, ns={args.namespace})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
