from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from exp6_common import DEFAULT_BASE_STILL_THRESHOLDS, evaluate_base_still


def _sample(t, x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0):
    return {"t": t, "x": x, "y": y, "yaw": yaw,
            "vx": vx, "vy": vy, "wz": wz}


class BaseStillTest(unittest.TestCase):
    def test_still_window_passes(self):
        samples = [_sample(i * 0.1) for i in range(20)]
        result = evaluate_base_still(samples)
        self.assertEqual(result["result"], "PASS")
        self.assertLessEqual(result["max_speed_mps"], 0.02)
        self.assertLessEqual(result["max_displacement_m"], 0.02)

    def test_displacement_fails(self):
        samples = [_sample(i * 0.1, x=0.002 * i) for i in range(20)]
        result = evaluate_base_still(samples)
        self.assertEqual(result["result"], "FAIL")
        self.assertGreater(result["max_displacement_m"], 0.02)

    def test_speed_fails(self):
        samples = [_sample(i * 0.1, vx=0.03) for i in range(20)]
        result = evaluate_base_still(samples)
        self.assertEqual(result["result"], "FAIL")
        self.assertGreater(result["max_speed_mps"], 0.02)

    def test_yaw_change_fails(self):
        samples = [_sample(i * 0.1, yaw=0.01 * i) for i in range(20)]
        result = evaluate_base_still(samples)
        self.assertEqual(result["result"], "FAIL")
        self.assertGreater(result["max_yaw_change_rad"], 0.02)

    def test_empty_is_unknown(self):
        result = evaluate_base_still([])
        self.assertEqual(result["result"], "UNKNOWN")
        self.assertEqual(result["samples"], 0)

    def test_few_samples_is_unknown(self):
        samples = [_sample(0.0), _sample(0.1)]
        result = evaluate_base_still(samples)
        self.assertEqual(result["result"], "UNKNOWN")

    def test_threshold_override(self):
        samples = [_sample(i * 0.1) for i in range(20)]
        thresholds = dict(DEFAULT_BASE_STILL_THRESHOLDS)
        thresholds["max_displacement_m"] = -1.0
        result = evaluate_base_still(samples, thresholds)
        self.assertEqual(result["result"], "FAIL")


if __name__ == "__main__":
    unittest.main()
