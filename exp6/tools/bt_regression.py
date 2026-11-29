#!/usr/bin/env python3
"""Behavior-tree regression without Gazebo.

A fake SkillCommand server feeds scripted successes/failures to the real
C++ mission server; the script checks retry, fallback, timeout and cancel.
Run after ``source scripts/env.sh``.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import (
    ActionClient,
    ActionServer,
    CancelResponse,
    GoalResponse,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from exp6_interfaces.action import ExecuteTask, SkillCommand

DETECTION = {
    "block_id": "cube_red_f1_a1",
    "color": "red",
    "confidence": 0.9,
    "block_base": [0.60, 0.0, 0.05],
    "yaw": 0.0,
    "base_pose": [0.0, 0.0, 0.30, 0.0],
    "preferred_yaw": 0.0,
}
STANCE = {
    "block_id": "cube_red_f1_a1",
    "stance_map": [0.50, 0.0, 0.06, 0.0],
    "standoff_m": 0.59,
    "clearance_m": 0.10,
    "block_map": [0.60, 0.0, 0.05],
    "preferred_yaw": 0.0,
}
SKILL_RESULTS = {
    "navigate_observe": {"pose": [0.0, 0.0, 0.30, 0.0]},
    "observe": DETECTION,
    "plan_stance": STANCE,
    "navigate_stance": {"pose": [0.50, 0.0, 0.06, 0.0],
                        "stance_yaw": 0.0},
    "revalidate": DETECTION,
    "grasp": {"block_id": "cube_red_f1_a1", "attached": True,
              "lift_height_m": 0.04},
    "retreat": {"distance": 0.35, "pose": [0.50, 0.0, 0.06, 0.0]},
    "navigate_bin": {"pose": [1.0, 0.0, 0.30, 0.0]},
    "place": {"target_model": "cube_red_f1_a1", "detached": True},
    "verify": {"inside_bin": True},
    "navigate_stairs": {"from_floor": "F1", "to_floor": "F2",
                        "direction": "up"},
    "set_floor": {"floor": "F2", "navigation_ready": True,
                  "localization_ready": True},
    "stow_arm": {"stowed": True},
    "stop": {"stopped": True},
}

CASES = {
    "all_success": {
        "expect_success": True,
        "expect_code": "",
        "expect_min_retries": 0,
        "expect_min_fallbacks": 0,
    },
    "grasp_retry": {
        "fail_first_n": {"grasp": (1, "GRASP_MISALIGNED", True)},
        "expect_success": True,
        "expect_code": "",
        "expect_min_retries": 1,
        "expect_min_fallbacks": 0,
    },
    "revalidate_fallback": {
        "fail_first_n": {"revalidate": (2, "REVALIDATE_FAILED", True)},
        "expect_success": True,
        "expect_code": "",
        "expect_min_retries": 1,
        "expect_min_fallbacks": 1,
    },
    "observe_failure": {
        "always_fail": {"observe": ("PERCEPTION_FAILED", True)},
        "expect_success": False,
        "expect_code": "PERCEPTION_FAILED",
    },
    "mission_timeout": {
        "delay": {"navigate_observe": 5.0},
        "mission_timeout_s": 1.0,
        "goal_timeout_s": 1.0,
        "expect_success": False,
        "expect_code": "MISSION_TIMEOUT",
    },
    "cancel": {
        "delay": {"navigate_observe": 5.0},
        "goal_timeout_s": 10.0,
        "cancel_after_s": 1.5,
        "expect_success": False,
        "expect_code": "TASK_CANCELED",
        "expect_cancel_seen": True,
    },
    "cross_floor_success": {
        "task_type": "cross_floor",
        "expect_success": True,
        "expect_code": "",
        "expect_min_retries": 0,
        "expect_min_fallbacks": 0,
    },
    "cross_floor_stair_failure": {
        "task_type": "cross_floor",
        "always_fail": {"navigate_stairs": ("STAIR_FAILED", False)},
        "expect_success": False,
        "expect_code": "STAIR_FAILED",
    },
    "cross_floor_grasp_retry": {
        "task_type": "cross_floor",
        "fail_first_n": {"grasp": (1, "GRASP_MISALIGNED", True)},
        "expect_success": True,
        "expect_code": "",
        "expect_min_retries": 1,
        "expect_min_fallbacks": 0,
    },
}


class FakeSkillServer(Node):
    def __init__(self, spec: dict, suffix: str) -> None:
        super().__init__(f"fake_skill_server_{suffix}", namespace="/robot1")
        self.spec = spec
        self.counts: dict[str, int] = {}
        self.lock = threading.Lock()
        self.cancel_seen = threading.Event()
        self.group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, SkillCommand, "skill/execute",
            execute_callback=self.execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=self.cancel,
            callback_group=self.group)

    def cancel(self, _goal_handle):
        self.cancel_seen.set()
        return CancelResponse.ACCEPT

    def _failure(self, skill: str, count: int):
        always = self.spec.get("always_fail", {}).get(skill)
        if always is not None:
            return always
        first = self.spec.get("fail_first_n", {}).get(skill)
        if first is not None:
            limit, code, retryable = first
            if count <= limit:
                return code, retryable
        return None

    @staticmethod
    def _leg_payload(skill: str, params_json: str) -> dict:
        try:
            params = json.loads(params_json or "{}")
        except json.JSONDecodeError:
            params = {}
        if skill == "plan_stance":
            params = params.get("detection", params)
        color = str(params.get("color", "red")).lower()
        floor = str(params.get("floor", "F2")).upper()
        block_id = f"cube_{color}_{floor.lower()}_a1"
        if skill == "observe":
            payload = dict(DETECTION)
            payload.update({"block_id": block_id, "color": color,
                            "floor": floor})
            return payload
        if skill == "plan_stance":
            payload = dict(STANCE)
            payload.update({"block_id": block_id, "color": color,
                            "floor": floor})
            return payload
        return dict(SKILL_RESULTS.get(skill, {}))

    def execute(self, goal_handle):
        request = goal_handle.request
        skill = request.skill
        with self.lock:
            count = self.counts.get(skill, 0) + 1
            self.counts[skill] = count
        delay = self.spec.get("delay", {}).get(skill)
        if delay:
            end = time.monotonic() + float(delay)
            while time.monotonic() < end:
                if goal_handle.is_cancel_requested:
                    self.cancel_seen.set()
                    result = SkillCommand.Result()
                    result.success = False
                    result.error_code = "TASK_CANCELED"
                    result.detail = "canceled"
                    result.retryable = False
                    result.result_json = "{}"
                    goal_handle.canceled()
                    return result
                time.sleep(0.05)
        failure = self._failure(skill, count)
        result = SkillCommand.Result()
        if failure is not None:
            code, retryable = failure
            result.success = False
            result.error_code = code
            result.detail = code
            result.retryable = bool(retryable)
            result.result_json = "{}"
            goal_handle.abort()
            return result
        result.success = True
        result.error_code = ""
        result.detail = "ok"
        result.retryable = False
        result.result_json = json.dumps(
            self._leg_payload(skill, request.params_json),
            ensure_ascii=False)
        goal_handle.succeed()
        return result


class MissionClient(Node):
    def __init__(self, suffix: str) -> None:
        super().__init__(f"bt_regression_client_{suffix}")
        self.client = ActionClient(
            self, ExecuteTask, "/robot1/mission/execute_task")
        self.cancel_client = self.create_client(
            Trigger, "/robot1/mission/cancel")
        self.states: list[str] = []

    def feedback(self, message) -> None:
        self.states.append(message.feedback.state)


def _write_config(path: Path, case: dict) -> None:
    timeout = float(case.get("mission_timeout_s", 20.0))
    lines = [
        "bt:",
        "  tree_file: pick_place.xml",
        "  cross_floor_tree_file: cross_floor.xml",
        "  tick_period_ms: 20",
        f"  mission_timeout_s: {timeout}",
        "  retry:",
        "    navigate_observe: 1",
        "    observe: 1",
        "    navigate_stance: 1",
        "    revalidate: 1",
        "    grasp: 1",
        "    retreat: 1",
        "    navigate_bin: 1",
        "    place: 1",
        "    verify: 2",
        "    navigate_stairs: 1",
        "    set_floor: 1",
        "    stow_arm: 1",
        "skills:",
    ]
    for skill in (
            "navigate_observe", "observe", "plan_stance", "navigate_stance",
            "revalidate", "grasp", "retreat", "navigate_bin", "place",
            "verify", "navigate_stairs", "set_floor", "stow_arm", "stop"):
        skill_timeout = 5.0 if skill == "navigate_observe" else 20.0
        lines += [f"  {skill}: {{timeout_s: {skill_timeout}}}"]
    lines += [
        "cross_floor:",
        f"  mission_timeout_s: {timeout}",
        "  stair_route: config/stair_route.yaml",
        "  legs:",
        "    - floor: F2",
        "      color: green",
        "      cube_model: cube_green_f2_a1",
        "      observe_target: f2_observe_table_a",
        "      bin_target: f2_bin_green",
        "      bin_model: bin_green_f2",
        "      place: true",
        "    - floor: F1",
        "      color: red",
        "      cube_model: cube_red_f1_a1",
        "      observe_target: f1_observe_table_a",
        "      bin_target: f1_bin_red",
        "      bin_model: bin_red_f1",
        "      place: true",
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _start_mission(config: Path, logs_dir: Path, run_id: str, log_file) -> subprocess.Popen:
    args = [
        "ros2", "run", "exp6_mission", "mission_server",
        "--ros-args", "-r", "__ns:=/robot1",
        "-p", f"config_file:={config}",
        "-p", "robot_id:=robot1",
        "-p", f"run_id:={run_id}",
        "-p", f"logs_dir:={logs_dir}",
        "-p", "case:=bt-regression",
        "-p", f"test_id:={run_id}",
        "-p", "seed:=7",
    ]
    return subprocess.Popen(
        args, stdout=log_file, stderr=subprocess.STDOUT,
        start_new_session=True)


def _stop_process(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=3)


def _read_events(logs_dir: Path, run_id: str) -> list[dict]:
    events: list[dict] = []
    directory = logs_dir / run_id / "robot1"
    if not directory.is_dir():
        return events
    for path in sorted(directory.glob("*.jsonl")):
        for line in path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                try:
                    events.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return events


def run_case(name: str, case: dict, keep: bool) -> dict:
    temp = Path(tempfile.mkdtemp(prefix=f"exp6-bt-{name}-"))
    config = temp / "mission.yaml"
    logs = temp / "logs"
    logs.mkdir()
    _write_config(config, case)
    run_id = f"bt-{name}"
    log_file = (temp / "mission.log").open("w", encoding="utf-8")

    fake = FakeSkillServer(case, name)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fake)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    client = MissionClient(name)
    proc = _start_mission(config, logs, run_id, log_file)
    started = time.monotonic()
    result_payload = {
        "case": name,
        "success": False,
        "error_code": "NO_RESULT",
        "detail": "",
        "elapsed_s": None,
        "bt_retry_count": 0,
        "bt_fallback_count": 0,
        "bt_nodes": [],
        "fake_counts": {},
        "cancel_seen": False,
        "passed": False,
        "reason": "",
    }
    try:
        if not client.client.wait_for_server(timeout_sec=20.0):
            result_payload["reason"] = "mission action server unavailable"
            return result_payload
        goal = ExecuteTask.Goal()
        goal.task_id = f"bt-{name}"
        goal.target_color = "red"
        goal.task_type = str(case.get("task_type", "pick_place"))
        goal.place = True
        goal.timeout_s = float(case.get("goal_timeout_s", 10.0))
        send_future = client.client.send_goal_async(
            goal, feedback_callback=client.feedback)
        rclpy.spin_until_future_complete(client, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            result_payload["reason"] = "mission goal rejected"
            return result_payload
        result_future = handle.get_result_async()
        cancel_after = float(case.get("cancel_after_s", 0.0))
        cancel_sent = False
        deadline = time.monotonic() + float(case.get("goal_timeout_s", 10.0)) + 10.0
        while not result_future.done() and time.monotonic() < deadline:
            if (cancel_after > 0.0 and not cancel_sent
                    and time.monotonic() - started >= cancel_after):
                if client.cancel_client.wait_for_service(timeout_sec=2.0):
                    request = Trigger.Request()
                    future = client.cancel_client.call_async(request)
                    rclpy.spin_until_future_complete(
                        client, future, timeout_sec=5.0)
                cancel_sent = True
            rclpy.spin_once(client, timeout_sec=0.1)
        if not result_future.done():
            result_payload["reason"] = "mission client timeout"
            return result_payload
        result = result_future.result().result
        elapsed = time.monotonic() - started
        events = _read_events(logs, run_id)
        result_payload.update({
            "success": bool(result.success),
            "error_code": result.error_code,
            "detail": result.detail,
            "elapsed_s": round(elapsed, 2),
            "bt_nodes": [event.get("state_to") for event in events
                         if event.get("event") == "bt.node_enter"],
            "bt_retry_count": sum(
                1 for event in events if event.get("event") == "bt.retry"),
            "bt_fallback_count": sum(
                1 for event in events if event.get("event") == "bt.fallback"),
            "fake_counts": dict(fake.counts),
            "cancel_seen": fake.cancel_seen.is_set(),
        })
        passed = True
        expect_success = bool(case.get("expect_success", True))
        if bool(result.success) != expect_success:
            passed = False
            result_payload["reason"] = "success mismatch"
        expect_code = str(case.get("expect_code", ""))
        if result.error_code != expect_code:
            passed = False
            result_payload["reason"] = (
                f"error_code {result.error_code!r} != {expect_code!r}")
        min_retries = int(case.get("expect_min_retries", 0))
        if result_payload["bt_retry_count"] < min_retries:
            passed = False
            result_payload["reason"] = "retry count below expectation"
        min_fallbacks = int(case.get("expect_min_fallbacks", 0))
        if result_payload["bt_fallback_count"] < min_fallbacks:
            passed = False
            result_payload["reason"] = "fallback count below expectation"
        if case.get("expect_cancel_seen") and not fake.cancel_seen.is_set():
            passed = False
            result_payload["reason"] = "fake skill did not receive cancel"
        result_payload["passed"] = passed
        return result_payload
    finally:
        _stop_process(proc)
        log_file.close()
        executor.shutdown()
        thread.join(timeout=5.0)
        fake.destroy_node()
        client.destroy_node()
        # Let ROS discovery drop the old mission/fake nodes before the next
        # case starts with the same names.
        time.sleep(1.0)
        if not keep:
            shutil.rmtree(temp, ignore_errors=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", action="append", default=[],
                        help="case name; repeat to select multiple")
    parser.add_argument("--all", action="store_true")
    parser.add_argument("--keep", action="store_true")
    args = parser.parse_args()
    if shutil.which("ros2") is None:
        print("source scripts/env.sh before running bt_regression.py")
        return 2
    selected = args.case or (list(CASES) if args.all or not args.case else [])
    missing = [name for name in selected if name not in CASES]
    if missing:
        print(f"unknown cases: {missing}; available: {list(CASES)}")
        return 2

    rclpy.init()
    results = []
    try:
        for name in selected:
            print(f"[bt-regression] case={name}", flush=True)
            result = run_case(name, CASES[name], args.keep)
            results.append(result)
            print(json.dumps(result, ensure_ascii=False, indent=2),
                  flush=True)
    finally:
        rclpy.shutdown()
    failed = [item["case"] for item in results if not item["passed"]]
    print(json.dumps({
        "passed": not failed,
        "failed": failed,
        "cases": results,
    }, ensure_ascii=False, indent=2))
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
