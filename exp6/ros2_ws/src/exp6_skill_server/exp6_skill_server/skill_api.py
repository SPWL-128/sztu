"""Uniform skill context, timeout/cancel handling and ROS call helpers."""

from __future__ import annotations

import json
import threading
import time

from exp6_common import SkillError
from exp6_common import error_codes as codes


class SkillContext:
    def __init__(self, node, goal_handle, task_id: str, timeout_s: float,
                 cancel_event: threading.Event, logger) -> None:
        self.node = node
        self.goal_handle = goal_handle
        self.task_id = task_id
        self.cancel_event = cancel_event
        self.logger = logger
        self.deadline = time.monotonic() + max(0.0, float(timeout_s))

    def remaining(self) -> float:
        return max(0.0, self.deadline - time.monotonic())

    def expired(self) -> bool:
        return self.remaining() <= 0.0

    def check(self) -> None:
        if self.cancel_event.is_set():
            raise SkillError(codes.TASK_CANCELED, "skill cancel requested")
        if (self.goal_handle is not None
                and self.goal_handle.is_cancel_requested):
            raise SkillError(codes.TASK_CANCELED, "skill goal canceled")

    def timeout(self, default: float) -> float:
        default = max(0.0, float(default))
        remaining = self.remaining()
        if remaining <= 0.0:
            raise SkillError(codes.SKILL_TIMEOUT, "skill deadline exceeded",
                             retryable=True)
        return min(default, remaining) if default > 0.0 else remaining

    def sleep(self, seconds: float) -> None:
        end = time.monotonic() + max(0.0, float(seconds))
        while True:
            self.check()
            remaining = end - time.monotonic()
            if remaining <= 0.0:
                return
            time.sleep(min(0.1, remaining))

    def feedback(self, state: str, progress: float = 0.0,
                 detail: str = "") -> None:
        if self.goal_handle is None:
            return
        try:
            from exp6_interfaces.action import SkillCommand
            message = SkillCommand.Feedback()
            message.state = str(state)
            message.progress = float(progress)
            message.detail = str(detail)
            self.goal_handle.publish_feedback(message)
        except Exception:  # noqa: BLE001
            pass

    def event(self, event: str, **kwargs) -> None:
        self.logger.event(event, task_id=self.task_id, **kwargs)


def wait_future(ctx: SkillContext, future, timeout: float) -> bool:
    event = threading.Event()
    future.add_done_callback(lambda _future: event.set())
    end = time.monotonic() + max(0.0, float(timeout))
    while not event.wait(0.1):
        ctx.check()
        if time.monotonic() >= end:
            return False
    return True


def call_service(client, request, name: str, ctx: SkillContext,
                 timeout: float = 15.0):
    ctx.check()
    wait = ctx.timeout(timeout)
    if not client.wait_for_service(timeout_sec=wait):
        ctx.check()
        raise SkillError(codes.SERVICE_MISSING, f"{name} unavailable")
    future = client.call_async(request)
    if not wait_future(ctx, future, wait):
        if ctx.expired():
            raise SkillError(codes.SKILL_TIMEOUT, name, retryable=True)
        raise SkillError(codes.SERVICE_TIMEOUT, name, retryable=True)
    response = future.result()
    if response is None:
        raise SkillError(codes.SERVICE_TIMEOUT, name, retryable=True)
    return response


def call_action(client, goal, name: str, ctx: SkillContext,
                timeout: float):
    ctx.check()
    server_wait = ctx.timeout(15.0)
    if not client.wait_for_server(timeout_sec=server_wait):
        ctx.check()
        raise SkillError(codes.ACTION_MISSING, f"{name} unavailable")
    send_future = client.send_goal_async(goal)
    if not wait_future(ctx, send_future, ctx.timeout(10.0)):
        raise SkillError(codes.ACTION_TIMEOUT, f"{name} goal",
                         retryable=True)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        raise SkillError(codes.ACTION_REJECTED, f"{name} goal rejected")
    result_future = handle.get_result_async()
    deadline = time.monotonic() + ctx.timeout(timeout)
    while not result_future.done():
        try:
            ctx.check()
        except SkillError:
            handle.cancel_goal_async()
            raise
        if time.monotonic() >= deadline:
            handle.cancel_goal_async()
            if ctx.expired():
                raise SkillError(codes.SKILL_TIMEOUT, name, retryable=True)
            raise SkillError(codes.ACTION_TIMEOUT, name, retryable=True)
        time.sleep(0.1)
    return result_future.result().result


def parse_params(goal, required: tuple[str, ...] = ()) -> dict:
    try:
        params = json.loads(goal.params_json or "{}")
    except json.JSONDecodeError as exc:
        raise SkillError(codes.SKILL_BAD_REQUEST,
                         f"invalid params_json: {exc}") from exc
    if not isinstance(params, dict):
        raise SkillError(codes.SKILL_BAD_REQUEST, "params_json must be object")
    missing = [key for key in required if key not in params]
    if missing:
        raise SkillError(codes.SKILL_BAD_REQUEST,
                         f"missing params: {', '.join(missing)}")
    return params
