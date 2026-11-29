#!/usr/bin/env python3
"""Unit tests for the shared placement-verification geometry."""

from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

from exp6_common import evaluate_inside_bin


def _state(x=0.0, y=0.0, z=0.0, yaw=0.0, vx=0.0, vy=0.0, vz=0.0):
    pose = SimpleNamespace(
        position=SimpleNamespace(x=x, y=y, z=z),
        orientation=SimpleNamespace(
            x=0.0, y=0.0,
            z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)))
    twist = SimpleNamespace(
        linear=SimpleNamespace(x=vx, y=vy, z=vz))
    return SimpleNamespace(pose=pose, twist=twist)


class PlacementVerifyTest(unittest.TestCase):
    def test_inside_center(self):
        payload = evaluate_inside_bin(
            _state(x=0.0, y=0.0, z=0.15),
            _state(x=0.0, y=0.0, z=0.0))
        self.assertTrue(payload["inside_xy"])
        self.assertTrue(payload["inside_z"])
        self.assertTrue(payload["at_rest"])
        self.assertTrue(payload["inside_bin"])
        self.assertEqual(payload["cube_local_xy_m"], [0.0, 0.0])

    def test_outside_xy(self):
        payload = evaluate_inside_bin(
            _state(x=0.30, y=0.0, z=0.15),
            _state(x=0.0, y=0.0, z=0.0))
        self.assertFalse(payload["inside_xy"])
        self.assertFalse(payload["inside_bin"])

    def test_outside_z_low_and_high(self):
        low = evaluate_inside_bin(
            _state(x=0.0, y=0.0, z=0.05),
            _state(x=0.0, y=0.0, z=0.0))
        high = evaluate_inside_bin(
            _state(x=0.0, y=0.0, z=0.31),
            _state(x=0.0, y=0.0, z=0.0))
        self.assertFalse(low["inside_z"])
        self.assertFalse(high["inside_z"])
        self.assertFalse(low["inside_bin"])
        self.assertFalse(high["inside_bin"])

    def test_moving_cube_is_not_at_rest(self):
        payload = evaluate_inside_bin(
            _state(x=0.0, y=0.0, z=0.15, vx=0.02),
            _state(x=0.0, y=0.0, z=0.0))
        self.assertFalse(payload["at_rest"])
        self.assertFalse(payload["inside_bin"])

    def test_bin_yaw_rotates_local_axes(self):
        payload = evaluate_inside_bin(
            _state(x=0.10, y=0.0, z=0.15),
            _state(x=0.0, y=0.0, z=0.0, yaw=math.pi / 2.0))
        self.assertAlmostEqual(payload["cube_local_xy_m"][0], 0.0,
                               places=6)
        self.assertAlmostEqual(payload["cube_local_xy_m"][1], -0.10,
                               places=6)
        self.assertTrue(payload["inside_bin"])


if __name__ == "__main__":
    unittest.main()
