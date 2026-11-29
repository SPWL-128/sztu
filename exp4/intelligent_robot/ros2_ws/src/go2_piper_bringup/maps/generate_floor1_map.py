#!/usr/bin/env python3
"""Generate the matching 5 cm occupancy map for floor1_navigation.world."""
from __future__ import annotations
from pathlib import Path

RESOLUTION = 0.05
WIDTH, HEIGHT = 220, 140
ORIGIN_X, ORIGIN_Y = -5.5, -3.5


def cell(x: float, y: float) -> tuple[int, int]:
    return int((x - ORIGIN_X) / RESOLUTION), int((y - ORIGIN_Y) / RESOLUTION)


grid = [[254 for _ in range(WIDTH)] for _ in range(HEIGHT)]


def occupied(x0: float, y0: float, x1: float, y1: float) -> None:
    ix0, iy0 = cell(x0, y0)
    ix1, iy1 = cell(x1, y1)
    for iy in range(max(0, iy0), min(HEIGHT, iy1 + 1)):
        for ix in range(max(0, ix0), min(WIDTH, ix1 + 1)):
            grid[iy][ix] = 0


occupied(-5.5, -3.5, 5.5, -3.40)
occupied(-5.5, 3.40, 5.5, 3.5)
occupied(-5.5, -3.5, -5.40, 3.5)
occupied(5.40, -3.5, 5.5, 3.5)
occupied(-0.05, -3.5, 0.05, -1.20)
occupied(-0.05, 1.20, 0.05, 3.5)
occupied(0.0, 1.35, 1.50, 1.45)
occupied(4.80, 1.35, 5.5, 1.45)
occupied(4.15, 2.025, 4.75, 2.575)

# PGM rows run top-to-bottom while the map origin is at the lower-left.
out = Path(__file__).with_name("floor1.pgm")
with out.open("w", encoding="ascii") as stream:
    stream.write(f"P2\n{WIDTH} {HEIGHT}\n255\n")
    for row in reversed(grid):
        stream.write(" ".join(map(str, row)) + "\n")
