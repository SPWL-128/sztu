#!/usr/bin/env python3
"""Unit tests for SkillContext, params and result serialization."""

from __future__ import annotations

import json
import threading
import time
import unittest
from types import SimpleNamespace

from exp6_common import SkillError, SkillResult
from exp6_common import error_codes as codes
from exp6_skill_server.skill_api import SkillContext, parse_params


class _FakeGoalHandle:
    def __init__(self):
        self.is_cancel_requested = False

    def publish_feedback(self, _message):
        pass


class _FakeLogger:
    def __init__(self):
        self.events = []

    def event(self, event, **kwargs):
        self.events.append((event, kwargs))


class SkillContextTest(unittest.TestCase):
    def test_cancel_check(self):
        cancel = threading.Event()
        ctx = SkillContext(
            None, _FakeGoalHandle(), "t1", 5.0, cancel, _FakeLogger())
        ctx.check()
        cancel.set()
        with self.assertRaises(SkillError) as caught:
            ctx.check()
        self.assertEqual(caught.exception.code, codes.TASK_CANCELED)

    def test_deadline(self):
        ctx = SkillContext(
            None, _FakeGoalHandle(), "t1", 0.05,
            threading.Event(), _FakeLogger())
        time.sleep(0.06)
        with self.assertRaises(SkillError) as caught:
            ctx.timeout(1.0)
        self.assertEqual(caught.exception.code, codes.SKILL_TIMEOUT)
        self.assertTrue(caught.exception.retryable)

    def test_feedback_and_event(self):
        logger = _FakeLogger()
        ctx = SkillContext(
            None, _FakeGoalHandle(), "t1", 5.0,
            threading.Event(), logger)
        ctx.feedback("RUNNING", 0.5, "ok")
        ctx.event("skill.started", data={"skill": "stop"})
        self.assertEqual(logger.events[0][0], "skill.started")
        self.assertEqual(logger.events[0][1]["task_id"], "t1")


class ParseParamsTest(unittest.TestCase):
    def test_valid(self):
        goal = SimpleNamespace(params_json='{"detection": {"block_id": "cube"}}')
        params = parse_params(goal, ("detection",))
        self.assertEqual(params["detection"]["block_id"], "cube")

    def test_invalid_json(self):
        goal = SimpleNamespace(params_json="{")
        with self.assertRaises(SkillError) as caught:
            parse_params(goal)
        self.assertEqual(caught.exception.code, codes.SKILL_BAD_REQUEST)

    def test_missing_key(self):
        goal = SimpleNamespace(params_json="{}")
        with self.assertRaises(SkillError) as caught:
            parse_params(goal, ("detection",))
        self.assertEqual(caught.exception.code, codes.SKILL_BAD_REQUEST)


class SkillResultTest(unittest.TestCase):
    def test_to_json(self):
        result = SkillResult(True, result={"block_id": "cube_red"})
        self.assertEqual(json.loads(result.to_json()),
                         {"block_id": "cube_red"})


if __name__ == "__main__":
    unittest.main()
