#!/usr/bin/env python3
"""Build the M2.2 PoC URDF from the exp6 Go2+Piper description.

The converter from ``go2_piper_description`` already repairs the legacy model
(meshes, foot contacts, Piper inertials, actuator dynamics, ros2_control).
For the PoC we keep only ``gazebo_ros2_control`` and the two p3d odometry
plugins; grasp, force assist and all sensors are stripped so the gait is the
only thing that can move the base.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def _find_root() -> Path:
    env = os.environ.get("EXP6_ROOT")
    if env:
        return Path(env)
    for candidate in Path(__file__).resolve().parents:
        if (candidate / "ros2_ws" / "src" / "go2_piper_description").is_dir():
            return candidate
    raise RuntimeError("cannot locate exp6 root; set EXP6_ROOT")


def _strip_to_locomotion_only(urdf_path: Path) -> None:
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    keep_plugins = {"gazebo_ros2_control", "ground_truth_odom", "odom_world"}
    for gazebo in root.findall("gazebo"):
        for plugin in list(gazebo.findall("plugin")):
            if plugin.get("name") not in keep_plugins:
                gazebo.remove(plugin)
    for parent in list(root.iter()):
        for sensor in list(parent.findall("sensor")):
            if sensor.get("name") != "base_imu":
                parent.remove(sensor)
    if hasattr(ET, "indent"):
        ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="unicode", xml_declaration=False)


LEG_JOINTS = [
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
]


def _set_leg_command_interface(root: ET.Element, interface: str) -> None:
    for joint in root.findall("./ros2_control/joint"):
        if joint.get("name") not in LEG_JOINTS:
            continue
        for command in joint.findall("command_interface"):
            command.set("name", interface)


ARM_LINKS = {
    "piper_l_base", "Link1", "Link2", "Link3", "Link4", "Link5",
    "Link6", "Link7", "Link8", "end_effector",
}


def _scale_arm_mass(root: ET.Element, scale: float) -> None:
    """Scale Piper arm mass/inertia for the PoC.

    The real Piper arm is ~4.18 kg (22% of the 19.3 kg robot).  The user
    accepted a simulation-only mass simplification so CHAMP can be evaluated
    without carrying the full manipulator payload.  Geometry, joint limits and
    the folded pose are unchanged; mass and inertia are scaled together, which
    is a documented simplification, not a claim about the real Piper.
    """
    if scale <= 0.0:
        raise ValueError("arm mass scale must be positive")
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


def _tune_foot_contacts(root: ET.Element) -> None:
    """Use CHAMP's reference foot contact tuning instead of the WBC values.

    The WBC model used mu=2.0 with maxVel=0.01, which makes planted feet stick
    and drag during a gait cycle.  The upstream Go2 CHAMP model uses lower
    friction and no correction-velocity clamp.
    """
    for leg in ("FL", "FR", "RL", "RR"):
        for gazebo in root.findall("gazebo"):
            if gazebo.get("reference") != f"{leg}_foot":
                continue
            for child in list(gazebo):
                gazebo.remove(child)
            ET.SubElement(gazebo, "mu1").text = "1.2"
            ET.SubElement(gazebo, "mu2").text = "1.2"
            ET.SubElement(gazebo, "kp").text = "10000000"
            ET.SubElement(gazebo, "kd").text = "100"
            ET.SubElement(gazebo, "minDepth").text = "0.01"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--controllers", type=Path, required=True)
    parser.add_argument("--startup-pose", type=Path)
    parser.add_argument("--description-src", type=Path)
    parser.add_argument("--contract", type=Path)
    parser.add_argument(
        "--leg-interface", choices=("effort", "position"), default="effort")
    parser.add_argument("--arm-mass-scale", type=float, default=1.0)
    args = parser.parse_args()

    root = _find_root()
    description_src = args.description_src or (
        root / "ros2_ws" / "src" / "go2_piper_description")
    startup_pose = args.startup_pose or (
        Path(__file__).resolve().parents[1] / "config" / "startup_pose.json")
    contract = args.contract or (
        root / "ros2_ws" / "src" / "go2_piper_wbc" / "config"
        / "policy_contract.yaml")

    sys.path.insert(0, str(description_src / "scripts"))
    import convert_legacy_urdf as converter

    converter.CONTROLLERS_PATH = args.controllers
    args.out.parent.mkdir(parents=True, exist_ok=True)
    converter.convert(
        description_src / "legacy" / "urdf" / "go2_piper.urdf",
        args.out,
        contract_path=contract,
        startup_pose_path=startup_pose,
        demo_plugins=False,
        namespace="/",
        frame_prefix="",
    )
    _strip_to_locomotion_only(args.out)
    tree = ET.parse(args.out)
    _tune_foot_contacts(tree.getroot())
    _scale_arm_mass(tree.getroot(), args.arm_mass_scale)
    if args.leg_interface != "effort":
        _set_leg_command_interface(tree.getroot(), args.leg_interface)
    if hasattr(ET, "indent"):
        ET.indent(tree, space="  ")
    tree.write(args.out, encoding="unicode", xml_declaration=False)
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
