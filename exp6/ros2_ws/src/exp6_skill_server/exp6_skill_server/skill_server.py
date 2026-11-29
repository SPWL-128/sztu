#!/usr/bin/env python3
"""Generic skill gateway for the exp6 pick-and-place mission."""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from exp6_common import EventLogger, SkillError, make_run_id
from exp6_common import error_codes as codes
from exp6_interfaces.action import SkillCommand

from .config import load_yaml
from .skill_api import SkillContext, parse_params
from .skills.arm import ArmSkills
from .skills.navigation import NavigationSkills
from .skills.perception import PerceptionSkills
from .skills.stair import StairSkills
from .skills.verify import VerifySkills

DEFAULT_SKILL_TIMEOUTS = {
    "navigate_observe": 1200.0,
    "observe": 120.0,
    "plan_stance": 15.0,
    "navigate_stance": 1200.0,
    "revalidate": 120.0,
    "grasp": 90.0,
    "retreat": 30.0,
    "navigate_bin": 1200.0,
    "place": 60.0,
    "verify": 15.0,
    "navigate_stairs": 600.0,
    "set_floor": 120.0,
    "stow_arm": 60.0,
    "stop": 5.0,
}


class SkillServer(Node):
    def __init__(self) -> None:
        super().__init__("skill_server")
        self.declare_parameter("config_file", "")
        self.declare_parameter("nav_targets", "")
        self.declare_parameter("world_layout", "")
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("seed", 7)
        self.declare_parameter("max_roll_rad", 0.30)
        self.declare_parameter("max_pitch_rad", 0.40)
        self.declare_parameter("min_base_height_m", 0.22)

        self.config = load_yaml(str(self.get_parameter("config_file").value))
        self.nav_targets = load_yaml(str(self.get_parameter("nav_targets").value))
        self.world_layout = load_yaml(
            str(self.get_parameter("world_layout").value))
        self.robot_id = str(self.get_parameter("robot_id").value)
        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.logger = EventLogger(
            run_id=self.run_id, robot_id=self.robot_id, node="exp6_skill",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
            async_write=True)

        skills_cfg = self.config.get("skills") or {}
        self.skill_timeouts = {}
        for name, cfg in skills_cfg.items():
            if isinstance(cfg, dict):
                self.skill_timeouts[name] = float(
                    cfg.get("timeout_s", DEFAULT_SKILL_TIMEOUTS.get(name,
                                                                     60.0)))

        self.cancel_event = threading.Event()
        self._busy = False
        self._lock = threading.Lock()
        self._group = ReentrantCallbackGroup()
        self.state_pub = self.create_publisher(String, "skill/state", 10)

        self.navigation = NavigationSkills(
            self, self.config, self.nav_targets, self.robot_id,
            self._group, self.cancel_event)
        self.arm = ArmSkills(
            self, self.config, self.world_layout, self.navigation,
            self._group)
        self.navigation.arm = self.arm
        self.perception = PerceptionSkills(
            self, self.config, self.nav_targets, self.navigation,
            self.arm, self._group)
        self.stair = StairSkills(
            self, self.config, self.world_layout, self.navigation,
            self.arm, self.robot_id, self._group)
        self.verify_skills = VerifySkills(
            self, self.config, self.world_layout, self._group)

        self.action_server = ActionServer(
            self, SkillCommand, "skill/execute",
            execute_callback=self._execute,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._group)
        self.get_logger().info(
            f"skill_server ready robot={self.robot_id} "
            f"skills={sorted(DEFAULT_SKILL_TIMEOUTS)}")

    def _goal_cb(self, _goal_request):
        with self._lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        self.cancel_event.set()
        return CancelResponse.ACCEPT

    def _skill_timeout(self, skill: str) -> float:
        return float(self.skill_timeouts.get(
            skill, DEFAULT_SKILL_TIMEOUTS.get(skill, 60.0)))

    def _publish_state(self, state: str, skill: str, detail: str = "") -> None:
        message = String()
        message.data = json.dumps({
            "state": state,
            "skill": skill,
            "detail": detail,
        }, ensure_ascii=False)
        self.state_pub.publish(message)

    def _dispatch(self, skill: str, request, ctx: SkillContext) -> dict:
        if skill == "navigate_observe":
            return self.navigation.navigate_observe(
                ctx, parse_params(request))
        if skill == "observe":
            return self.perception.observe(ctx, parse_params(request))
        if skill == "plan_stance":
            return self.arm.plan_stance(
                ctx, parse_params(request))
        if skill == "navigate_stance":
            return self.navigation.navigate_stance(
                ctx, parse_params(request))
        if skill == "revalidate":
            return self.perception.revalidate(
                ctx, parse_params(request))
        if skill == "grasp":
            return self.arm.grasp(
                ctx, parse_params(request))
        if skill == "retreat":
            return self.navigation.retreat(
                ctx, parse_params(request))
        if skill == "navigate_bin":
            return self.navigation.navigate_bin(
                ctx, parse_params(request))
        if skill == "place":
            return self.arm.place(
                ctx, parse_params(request))
        if skill == "verify":
            return self.verify_skills.verify(
                ctx, parse_params(request))
        if skill == "navigate_stairs":
            return self.stair.navigate_stairs(
                ctx, parse_params(request))
        if skill == "set_floor":
            return self.stair.set_floor(
                ctx, parse_params(request))
        if skill == "stow_arm":
            return self.stair.stow_arm(
                ctx, parse_params(request))
        if skill == "stop":
            return self.navigation.stop(ctx, parse_params(request))
        raise SkillError(
            codes.SKILL_BAD_REQUEST, f"unknown skill: {skill}")

    def _execute(self, goal_handle):
        request = goal_handle.request
        skill = str(request.skill)
        timeout = float(request.timeout_s) if request.timeout_s > 0.0 else \
            self._skill_timeout(skill)
        if not goal_handle.is_cancel_requested:
            self.cancel_event.clear()
        ctx = SkillContext(
            self, goal_handle, request.task_id, timeout,
            self.cancel_event, self.logger)
        started = time.monotonic()
        result = SkillCommand.Result()
        result.success = False
        result.error_code = ""
        result.detail = ""
        result.retryable = False
        result.result_json = "{}"
        self._publish_state("RUNNING", skill)
        self.logger.event(
            "skill.started", task_id=request.task_id,
            data={"skill": skill, "timeout_s": timeout,
                  "params": request.params_json[:512]})
        try:
            payload = self._dispatch(skill, request, ctx)
            result.success = True
            result.error_code = ""
            result.detail = "ok"
            result.retryable = False
            result.result_json = json.dumps(
                payload, ensure_ascii=False, separators=(",", ":"))
            goal_handle.succeed()
        except SkillError as exc:
            result.success = False
            result.error_code = exc.code
            result.detail = exc.detail
            result.retryable = exc.retryable
            result.result_json = "{}"
            self.logger.event(
                "skill.failed", level="ERROR", critical=True,
                task_id=request.task_id, error_code=exc.code,
                data={"skill": skill, "detail": exc.detail,
                      "retryable": exc.retryable})
            if (exc.code == codes.TASK_CANCELED
                    and goal_handle.is_cancel_requested):
                goal_handle.canceled()
            else:
                goal_handle.abort()
        except Exception as exc:  # noqa: BLE001
            result.success = False
            result.error_code = codes.SKILL_INTERNAL_ERROR
            result.detail = str(exc)
            result.retryable = False
            result.result_json = "{}"
            self.logger.event(
                "skill.failed", level="ERROR", critical=True,
                task_id=request.task_id,
                error_code=codes.SKILL_INTERNAL_ERROR,
                data={"skill": skill, "detail": str(exc),
                      "retryable": False})
            goal_handle.abort()
        finally:
            if not result.success:
                self.navigation.publish_twist(0.0, 0.0, 0.0)
            elapsed = time.monotonic() - started
            self.logger.event(
                "skill.result", critical=True, task_id=request.task_id,
                error_code=result.error_code,
                data={"skill": skill, "success": result.success,
                      "retryable": result.retryable,
                      "detail": result.detail,
                      "elapsed_s": round(elapsed, 3)})
            self._publish_state(
                "SUCCEEDED" if result.success else "FAILED",
                skill, result.detail)
            with self._lock:
                self._busy = False
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SkillServer()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.logger.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
