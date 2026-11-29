#!/usr/bin/env python3
"""Convert the composed URDF to SDF and bake the startup joint pose.

``gz sdf -p`` drops the non-URDF ``<ros2_control>`` element, so it is
re-embedded here.  The gazebo_ros2_control parameter file is also rewritten to
the per-robot YAML path.  Every joint listed in the startup pose gets an
``<initial_position>`` so the model spawns in its standing/folded pose instead
of sweeping through zero.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path
import xml.etree.ElementTree as ET


def _run_sdf(input_path: Path) -> str:
    result = subprocess.run(
        ["gz", "sdf", "-p", str(input_path)], capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stdout)
        sys.stderr.write(result.stderr)
        raise SystemExit(result.returncode)
    return result.stdout


def _bake_initial_positions(root: ET.Element, pose: dict[str, float]) -> int:
    count = 0
    for name, value in pose.items():
        joint = next((
            element for element in root.iter("joint")
            if element.get("name") == name and element.get("type") is not None
        ), None)
        if joint is None:
            continue
        axis = joint.find("axis")
        if axis is None:
            continue
        for existing in list(axis.findall("initial_position")):
            axis.remove(existing)
        initial = ET.Element("initial_position")
        initial.text = f"{float(value):g}"
        xyz = axis.find("xyz")
        insert_at = list(axis).index(xyz) + 1 if xyz is not None else 0
        axis.insert(insert_at, initial)
        count += 1
    return count


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--startup", required=True, type=Path)
    parser.add_argument("--controllers", required=True, type=Path)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--entity", required=True)
    args = parser.parse_args()

    sdf_text = _run_sdf(args.input)
    urdf_text = args.input.read_text(encoding="utf-8")
    control_match = re.search(
        r"<ros2_control[^>]*>.*?</ros2_control>", urdf_text, re.S)
    if control_match is None:
        sys.stderr.write(f"no <ros2_control> element in {args.input}\n")
        return 1
    if "<ros2_control" not in sdf_text:
        model_open = re.search(r"<model[^>]*>", sdf_text)
        if model_open is None:
            sys.stderr.write("no <model> element in converted SDF\n")
            return 1
        sdf_text = sdf_text.replace(
            model_open.group(0),
            model_open.group(0) + "\n" + control_match.group(0), 1)

    root = ET.fromstring(sdf_text)
    model = root.find("model")
    if model is None:
        sys.stderr.write("no <model> in SDF\n")
        return 1
    model.set("name", args.entity)
    static = model.find("static")
    if static is None:
        static = ET.SubElement(model, "static")
    static.text = "false"

    for plugin in root.iter("plugin"):
        if plugin.get("name") != "gazebo_ros2_control":
            continue
        parameters = plugin.find("parameters")
        if parameters is None:
            parameters = ET.SubElement(plugin, "parameters")
        parameters.text = str(args.controllers)
        ros = plugin.find("ros")
        if ros is None:
            ros = ET.SubElement(plugin, "ros")
        namespace = ros.find("namespace")
        if namespace is None:
            namespace = ET.SubElement(ros, "namespace")
        namespace.text = args.namespace

    pose = {
        str(name): float(value)
        for name, value in json.loads(
            args.startup.read_text(encoding="utf-8")).items()
    }
    baked = _bake_initial_positions(root, pose)

    if hasattr(ET, "indent"):
        ET.indent(root, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    print(f"wrote {args.output} ({baked} initial joint positions)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
