#!/usr/bin/env python3
"""Generate exp6 static furniture and cube models from one set of dimensions."""

from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]

TABLE = {
    "top": (0.90, 0.60, 0.04),
    "top_z": 0.73,
    "leg": (0.05, 0.05, 0.71),
    "leg_xy": (0.40, 0.25),
    "leg_z": 0.355,
}

BIN = {
    "outer": (0.48, 0.48),
    # Demo: shallow open bin (0.48 x 0.48 x 0.22) so the ViperX can reach
    # the drop point near the bin centre; still visually an open container.
    "height": 0.20,
    "wall": 0.02,
    "bottom": 0.02,
}

CUBE_SIZE = 0.04
CUBE_MASS = 0.10

COLORS = {
    "red": ("0.75 0.05 0.05 1", "0.85 0.10 0.10 1"),
    "green": ("0.05 0.55 0.10 1", "0.10 0.70 0.15 1"),
    "blue": ("0.05 0.15 0.75 1", "0.10 0.25 0.90 1"),
}


def _material(parent: ET.Element, color: str) -> None:
    ambient, diffuse = COLORS[color]
    mat = ET.SubElement(parent, "material")
    ET.SubElement(mat, "ambient").text = ambient
    ET.SubElement(mat, "diffuse").text = diffuse
    ET.SubElement(mat, "specular").text = "0.05 0.05 0.05 1"


def _box(parent: ET.Element, name: str, size: tuple[float, float, float],
         pose: tuple[float, float, float], color: str | None = None,
         mu: float = 1.0, kind: str = "visual") -> None:
    element = ET.SubElement(parent, kind, {"name": name})
    ET.SubElement(element, "pose").text = " ".join(f"{v:g}" for v in pose)
    geometry = ET.SubElement(element, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = " ".join(f"{v:g}" for v in size)
    if color:
        _material(element, color)
    if kind == "collision":
        surface = ET.SubElement(element, "surface")
        friction = ET.SubElement(surface, "friction")
        ode = ET.SubElement(friction, "ode")
        ET.SubElement(ode, "mu").text = f"{mu:g}"
        ET.SubElement(ode, "mu2").text = f"{mu:g}"


def _model(name: str, static: bool) -> tuple[ET.Element, ET.Element]:
    root = ET.Element("sdf", {"version": "1.6"})
    model = ET.SubElement(root, "model", {"name": name})
    ET.SubElement(model, "static").text = "true" if static else "false"
    link = ET.SubElement(model, "link", {"name": "body"})
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass").text = "1.0"
    inertia = ET.SubElement(inertial, "inertia")
    for key in ("ixx", "iyy", "izz"):
        ET.SubElement(inertia, key).text = "0.01"
    for key in ("ixy", "ixz", "iyz"):
        ET.SubElement(inertia, key).text = "0"
    return root, link


def _write(root: ET.Element, directory: Path, name: str, description: str) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space="  ")
    (directory / "model.sdf").write_text(
        ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    config = (
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{name}</name>\n"
        "  <version>1.0</version>\n"
        '  <sdf version="1.6">model.sdf</sdf>\n'
        "  <author><name>exp6</name></author>\n"
        f"  <description>{description}</description>\n"
        "</model>\n"
    )
    (directory / "model.config").write_text(config, encoding="utf-8")


def gen_table(out: Path) -> None:
    name = "exp6_table"
    root, link = _model(name, static=True)
    size = TABLE["top"]
    _box(link, "top_visual", size, (0, 0, TABLE["top_z"]), None)
    _box(link, "top_collision", size, (0, 0, TABLE["top_z"]), mu=1.0, kind="collision")
    visual = link.find("visual[@name='top_visual']")
    mat = ET.SubElement(visual, "material")
    ET.SubElement(mat, "ambient").text = "0.55 0.36 0.20 1"
    ET.SubElement(mat, "diffuse").text = "0.66 0.45 0.26 1"
    ET.SubElement(mat, "specular").text = "0.05 0.05 0.05 1"
    lx, ly, lz = TABLE["leg"]
    ox, oy = TABLE["leg_xy"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            suffix = f"{'p' if sx > 0 else 'n'}{'p' if sy > 0 else 'n'}"
            _box(link, f"leg_{suffix}_visual", (lx, ly, lz),
                 (sx * ox, sy * oy, TABLE["leg_z"]))
            leg_visual = link.find(f"visual[@name='leg_{suffix}_visual']")
            mat = ET.SubElement(leg_visual, "material")
            ET.SubElement(mat, "ambient").text = "0.40 0.26 0.15 1"
            ET.SubElement(mat, "diffuse").text = "0.50 0.33 0.18 1"
            ET.SubElement(mat, "specular").text = "0.05 0.05 0.05 1"
            _box(link, f"leg_{suffix}_collision", (lx, ly, lz),
                 (sx * ox, sy * oy, TABLE["leg_z"]), mu=1.0, kind="collision")
    _write(root, out / name, name, "exp6 table 0.90x0.60x0.75 m")


def gen_bin(out: Path, color: str) -> None:
    name = f"exp6_bin_{color}"
    root, link = _model(name, static=True)
    width, depth = BIN["outer"]
    height = BIN["height"]
    wall = BIN["wall"]
    bottom = BIN["bottom"]
    _box(link, "bottom_visual", (width, depth, bottom), (0, 0, bottom / 2), color)
    _box(link, "bottom_collision", (width, depth, bottom), (0, 0, bottom / 2),
         mu=1.0, kind="collision")
    for i, (size, pose) in enumerate((
        ((width, wall, height), (0, depth / 2 - wall / 2, bottom / 2 + height / 2)),
        ((width, wall, height), (0, -depth / 2 + wall / 2, bottom / 2 + height / 2)),
        ((wall, depth - 2 * wall, height), (width / 2 - wall / 2, 0, bottom / 2 + height / 2)),
        ((wall, depth - 2 * wall, height), (-width / 2 + wall / 2, 0, bottom / 2 + height / 2)),
    )):
        _box(link, f"wall_{i}_visual", size, pose, color)
        _box(link, f"wall_{i}_collision", size, pose, mu=1.0, kind="collision")
    _write(root, out / name, name,
           f"exp6 open-top shallow bin 0.48x0.48x0.22 m ({color})")


def gen_cube(out: Path, color: str) -> None:
    name = f"exp6_cube_{color}"
    root = ET.Element("sdf", {"version": "1.6"})
    model = ET.SubElement(root, "model", {"name": name})
    ET.SubElement(model, "static").text = "false"
    ET.SubElement(model, "allow_auto_disable").text = "true"
    link = ET.SubElement(model, "link", {"name": "body"})
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass").text = f"{CUBE_MASS:g}"
    inertia = ET.SubElement(inertial, "inertia")
    value = CUBE_MASS * (CUBE_SIZE ** 2 + CUBE_SIZE ** 2) / 12.0
    for key in ("ixx", "iyy", "izz"):
        ET.SubElement(inertia, key).text = f"{value:.9g}"
    for key in ("ixy", "ixz", "iyz"):
        ET.SubElement(inertia, key).text = "0"
    size = (CUBE_SIZE, CUBE_SIZE, CUBE_SIZE)
    _box(link, "visual", size, (0, 0, 0), color)
    _box(link, "collision", size, (0, 0, 0), mu=3.0, kind="collision")
    _write(root, out / name, name,
           f"exp6 cube {CUBE_SIZE:g} m {CUBE_MASS:g} kg ({color})")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT / "assets" / "models")
    args = parser.parse_args()
    gen_table(args.out)
    for color in ("red", "green", "blue"):
        gen_bin(args.out, color)
        gen_cube(args.out, color)
    print(f"wrote exp6 models to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
