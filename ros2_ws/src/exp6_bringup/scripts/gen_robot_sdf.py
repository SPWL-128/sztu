#!/usr/bin/env python3
"""Generate one namespaced Go2+Piper SDF for a single robot.

The vendored description package builds the full model (sensors, grasp, base
assist).  M1 only needs ``gazebo_ros2_control`` plus visual/collision geometry,
so this script removes the other plugins and sensors after generation.
"""

from __future__ import annotations

import argparse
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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--entity", required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--frame-prefix", default="")
    parser.add_argument("--controllers", required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--target-model", default="target_cube")
    parser.add_argument("--target-z", type=float, default=0.305)
    parser.add_argument("--profile", choices=["m1", "m2"], default="m1")
    args = parser.parse_args()

    description = Path(get_package_share_directory("go2_piper_description"))
    wbc = Path(get_package_share_directory("go2_piper_wbc"))
    scripts = description / "scripts"
    input_urdf = description / "legacy" / "urdf" / "go2_piper.urdf"
    startup_pose = description / "config" / "startup_pose.json"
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
    ns = "/" + args.namespace.strip("/")
    controllers_yaml = args.out.with_suffix(".controllers.yaml")
    per_robot = {
        f"{ns}/controller_manager": {
            "ros__parameters": template["controller_manager"]["ros__parameters"],
        },
        f"{ns}/go2_piper_pd_controller": {
            "ros__parameters": template["go2_piper_pd_controller"]["ros__parameters"],
        },
        f"{ns}/arm_position_controller": {
            "ros__parameters": template["arm_position_controller"]["ros__parameters"],
        },
    }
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
