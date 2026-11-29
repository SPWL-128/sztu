#!/usr/bin/env python3
"""Deterministic retry-clock regression tests; no ROS nodes or robot commands."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

source = Path(__file__).resolve().parents[1] / 'src/quadruped_navigation/scripts/navigation_coordinator.py'
spec = importlib.util.spec_from_file_location('navigation_coordinator', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class RetryTests(unittest.TestCase):
    def setUp(self):
        self.state = SimpleNamespace(local_failure_since=None, awaiting_global=False,
                                     last_replan=0., local_failure_timeout=5.,
                                     global_response_timeout=120.)

    def retry(self, wall, valid=False):
        return module.Coordinator.needs_global_retry(self.state, wall, valid)

    def test_old_global_result_does_not_trigger_on_first_invalid_tick(self):
        self.assertFalse(self.retry(100.))
        self.assertFalse(self.retry(104.99))
        self.assertTrue(self.retry(105.))

    def test_recovery_resets_continuous_failure(self):
        self.assertFalse(self.retry(100.))
        self.assertFalse(self.retry(104., True))
        self.assertIsNone(self.state.local_failure_since)
        self.assertFalse(self.retry(110.))
        self.assertFalse(self.retry(114.99))
        self.assertTrue(self.retry(115.))

    def test_repeated_short_dropouts_do_not_accumulate(self):
        for wall in range(100, 160):
            self.assertFalse(self.retry(float(wall)))
            self.assertFalse(self.retry(wall + .1, True))

    def test_slow_global_planning_is_not_requeued_at_30_seconds(self):
        self.state.awaiting_global = True
        self.state.last_replan = 100.
        for wall in (101., 130., 150., 219.99):
            self.assertFalse(self.retry(wall))
        self.assertTrue(self.retry(220.))

    def test_new_result_gets_replan_cooldown(self):
        self.state.local_failure_since = 90.
        self.state.last_replan = 100.
        self.assertFalse(self.retry(104.99))
        self.assertTrue(self.retry(105.))


if __name__ == '__main__':
    unittest.main()
