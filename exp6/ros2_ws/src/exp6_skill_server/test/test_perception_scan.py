#!/usr/bin/env python3
"""Unit tests for the observation/revalidate scan loop."""

from __future__ import annotations

import unittest

from exp6_skill_server.skills.perception import scan_for_color


class _Detection:
    def __init__(self, color: str) -> None:
        self.color = color


class _Response:
    def __init__(self, detections=(), message: str = "") -> None:
        self.detections = list(detections)
        self.success = bool(self.detections)
        self.message = message


def _select_blue(response):
    for item in response.detections:
        if item.color == "blue":
            return item
    return None


class ScanForColorTest(unittest.TestCase):
    def _run(self, offsets, responses, attempts=1):
        queue = list(responses)
        moves = []
        settles = []

        def detect():
            return queue.pop(0)

        candidate, log, used_offset = scan_for_color(
            offsets,
            lambda offset: moves.append(offset),
            lambda: settles.append(True),
            detect,
            _select_blue,
            attempts=attempts,
            retry_gap=0.0,
        )
        return candidate, log, used_offset, moves, settles

    def test_empty_then_blue(self):
        candidate, log, used_offset, moves, _ = self._run(
            [0.0, 0.2],
            [_Response(message="no block detected"),
             _Response([_Detection("blue")])],
        )
        self.assertIsNotNone(candidate)
        self.assertEqual(candidate.color, "blue")
        self.assertEqual(used_offset, 0.2)
        self.assertEqual(moves, [0.0, 0.2])
        self.assertEqual(len(log), 1)
        self.assertEqual(log[0]["offset"], 0.0)
        self.assertEqual(log[0]["message"], "no block detected")

    def test_other_colors_do_not_abort_scan(self):
        candidate, log, used_offset, _, _ = self._run(
            [0.0, 0.2],
            [_Response([_Detection("red"), _Detection("green")]),
             _Response([_Detection("blue")])],
        )
        self.assertIsNotNone(candidate)
        self.assertEqual(used_offset, 0.2)
        self.assertEqual(len(log), 1)
        self.assertEqual(log[0]["colors"], ["green", "red"])

    def test_retry_same_offset(self):
        candidate, log, used_offset, _, _ = self._run(
            [0.0],
            [_Response(message="no block detected"),
             _Response([_Detection("blue")])],
            attempts=2,
        )
        self.assertIsNotNone(candidate)
        self.assertEqual(used_offset, 0.0)
        self.assertEqual(len(log), 1)
        self.assertEqual(log[0]["attempt"], 1)

    def test_all_empty_reports_every_attempt(self):
        candidate, log, used_offset, moves, settles = self._run(
            [0.0, 0.2],
            [_Response(message="no block detected") for _ in range(4)],
            attempts=2,
        )
        self.assertIsNone(candidate)
        self.assertIsNone(used_offset)
        self.assertEqual(len(log), 4)
        self.assertEqual(moves, [0.0, 0.2])
        self.assertEqual(len(settles), 2)
        self.assertEqual([item["attempt"] for item in log], [1, 2, 1, 2])


if __name__ == "__main__":
    unittest.main()
