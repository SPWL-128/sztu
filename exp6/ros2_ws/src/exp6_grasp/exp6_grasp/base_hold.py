"""Arm-motion / base-hold interlock for exp6_grasp.

The arm executor is the single choke point for mission arm motion.  Every
motion endpoint acquires a hard base hold first, waits until unitree_guide is
in fixed stand and reports zero motion, then publishes arm/motion_active for
the duration of the motion.  unitree_guide ignores cmd_vel while the request
heartbeat is alive.
"""

from __future__ import annotations

import json
import math
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from exp6_common import SkillError
from exp6_common import error_codes as codes


@dataclass
class GuideState:
    fsm: str = ""
    speed: float = 0.0
    yaw_rate: float = 0.0
    base_hold: bool = False
    stamp: float = 0.0


def parse_guide_state(raw: str) -> GuideState | None:
    try:
        data = json.loads(raw)
    except (TypeError, json.JSONDecodeError):
        return None
    if not isinstance(data, dict):
        return None
    try:
        vx = float(data.get("vx", 0.0))
        vy = float(data.get("vy", 0.0))
        wz = float(data.get("wz", 0.0))
    except (TypeError, ValueError):
        return None
    return GuideState(
        fsm=str(data.get("fsm", "")),
        speed=math.hypot(vx, vy),
        yaw_rate=abs(wz),
        base_hold=bool(data.get("base_hold", False)),
        stamp=time.monotonic(),
    )


class BaseHoldGuard:
    def __init__(self, node, config: dict) -> None:
        self.node = node
        cfg = config.get("arm_guard") or {}
        self.required = bool(cfg.get("required", True))
        self.heartbeat_hz = max(2.0, float(cfg.get("heartbeat_hz", 10.0)))
        self.hold_timeout_s = max(0.5, float(cfg.get("hold_timeout_s", 6.0)))
        self.settle_s = max(0.0, float(cfg.get("settle_s", 0.5)))
        self.max_speed_mps = max(0.0, float(cfg.get("max_speed_mps", 0.05)))
        self.max_yaw_rate_radps = max(
            0.0, float(cfg.get("max_yaw_rate_radps", 0.10)))
        self.violation_s = max(0.0, float(cfg.get("violation_s", 0.3)))
        self.lock_timeout_s = max(
            0.0, float(cfg.get("motion_lock_timeout_s", 5.0)))

        self._lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._guide = GuideState()
        self._state_seen = False
        self._base_hold = False
        self._base_hold_seen = False
        self._moving = False
        self._error: SkillError | None = None
        self._violation_since: float | None = None
        self._max_speed = 0.0
        self._max_yaw_rate = 0.0
        self._heartbeat_stop: threading.Event | None = None
        self._heartbeat_thread: threading.Thread | None = None
        self._moving_event: threading.Event | None = None

        self._request_pub = node.create_publisher(
            Bool, "arm/motion_request", 10)
        self._active_pub = node.create_publisher(
            Bool, "arm/motion_active", 10)
        hold_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            Bool, "unitree_guide/base_hold", self._on_base_hold, hold_qos)
        node.create_subscription(
            String, "unitree_guide/state", self._on_state, 10)

    # ------------------------------------------------------------- callbacks
    def _on_base_hold(self, message: Bool) -> None:
        with self._state_lock:
            self._base_hold = bool(message.data)
            self._base_hold_seen = True

    def _on_state(self, message: String) -> None:
        state = parse_guide_state(message.data)
        if state is None:
            return
        now = time.monotonic()
        with self._state_lock:
            self._guide = state
            self._state_seen = True
            self._max_speed = max(self._max_speed, state.speed)
            self._max_yaw_rate = max(self._max_yaw_rate, state.yaw_rate)
            if not self._moving:
                return
            hold = (self._base_hold if self._base_hold_seen
                    else state.base_hold)
            violation = (
                not hold
                or state.fsm != "fixed stand"
                or state.speed > self.max_speed_mps
                or state.yaw_rate > self.max_yaw_rate_radps
            )
            if not violation:
                self._violation_since = None
                return
            if self._violation_since is None:
                self._violation_since = now
            elif (self._error is None
                  and now - self._violation_since >= self.violation_s):
                self._error = SkillError(
                    codes.BASE_MOVED,
                    f"base moved during arm motion: fsm={state.fsm} "
                    f"speed={state.speed:.3f} yaw_rate={state.yaw_rate:.3f}")

    # -------------------------------------------------------------- publish
    def _publish(self, publisher, value: bool) -> None:
        message = Bool()
        message.data = bool(value)
        publisher.publish(message)

    def _publish_request(self, value: bool) -> None:
        self._publish(self._request_pub, value)

    def _publish_active(self, value: bool) -> None:
        self._publish(self._active_pub, value)

    # ------------------------------------------------------------ heartbeat
    def _start_heartbeat(self) -> None:
        self._heartbeat_stop = threading.Event()
        self._moving_event = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True)
        self._heartbeat_thread.start()

    def _heartbeat_loop(self) -> None:
        period = 1.0 / self.heartbeat_hz
        stop = self._heartbeat_stop
        moving = self._moving_event
        while stop is not None and not stop.is_set():
            self._publish_request(True)
            if moving is not None and moving.is_set():
                self._publish_active(True)
            stop.wait(period)

    def _stop_heartbeat(self) -> None:
        stop = self._heartbeat_stop
        thread = self._heartbeat_thread
        if stop is not None:
            stop.set()
        if thread is not None:
            thread.join(timeout=2.0)
        self._heartbeat_thread = None
        self._heartbeat_stop = None
        self._publish_active(False)
        self._publish_request(False)

    # ------------------------------------------------------------ readiness
    def _snapshot(self) -> tuple[GuideState, bool, bool]:
        with self._state_lock:
            return (GuideState(**self._guide.__dict__),
                    self._base_hold, self._base_hold_seen)

    def _wait_for_hold(self) -> float:
        started = time.monotonic()
        deadline = started + self.hold_timeout_s
        settled_since: float | None = None
        while time.monotonic() < deadline:
            state, topic_hold, topic_seen = self._snapshot()
            hold = topic_hold if topic_seen else state.base_hold
            if not hold:
                settled_since = None
                time.sleep(0.02)
                continue
            fresh = (time.monotonic() - state.stamp) <= 1.0
            still = (fresh
                     and state.fsm == "fixed stand"
                     and state.speed <= self.max_speed_mps
                     and state.yaw_rate <= self.max_yaw_rate_radps)
            if still:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif time.monotonic() - settled_since >= self.settle_s:
                    return (time.monotonic() - started) * 1000.0
            else:
                settled_since = None
            time.sleep(0.02)
        state, _topic_hold, topic_seen = self._snapshot()
        if not topic_seen and not state.base_hold:
            raise SkillError(
                codes.BASE_HOLD_UNAVAILABLE,
                "unitree_guide base hold state not received")
        raise SkillError(
            codes.BASE_NOT_STILL,
            f"base did not settle: fsm={state.fsm} speed={state.speed:.3f} "
            f"yaw_rate={state.yaw_rate:.3f}")

    # --------------------------------------------------------------- public
    def should_abort(self) -> bool:
        with self._state_lock:
            return self._error is not None

    def check(self) -> None:
        with self._state_lock:
            error = self._error
        if error is not None:
            raise error

    def _reset_motion(self) -> None:
        with self._state_lock:
            self._error = None
            self._moving = False
            self._violation_since = None
            self._max_speed = 0.0
            self._max_yaw_rate = 0.0

    def _event(self, name: str, data: dict) -> None:
        logger = getattr(self.node, "logger", None)
        if logger is not None:
            logger.event(name, data=data)

    @contextmanager
    def arm_motion(self, kind: str):
        if not self._lock.acquire(timeout=self.lock_timeout_s):
            raise SkillError(codes.ARM_BUSY, "another arm motion is active")
        started = time.monotonic()
        self._reset_motion()
        error_code = ""
        hold_ms = 0.0
        try:
            if not self.required:
                state, _, _ = self._snapshot()
                self._event("arm.motion_start", {
                    "kind": kind, "hold_ms": 0.0,
                    "fsm": state.fsm, "speed": state.speed,
                    "yaw_rate": state.yaw_rate, "required": False})
                yield self
                return
            self._start_heartbeat()
            hold_ms = self._wait_for_hold()
            with self._state_lock:
                self._moving = True
                self._max_speed = 0.0
                self._max_yaw_rate = 0.0
                state = GuideState(**self._guide.__dict__)
            if self._moving_event is not None:
                self._moving_event.set()
            self._publish_active(True)
            self._event("arm.motion_start", {
                "kind": kind, "hold_ms": round(hold_ms, 1),
                "fsm": state.fsm, "speed": state.speed,
                "yaw_rate": state.yaw_rate, "required": True})
            yield self
            self.check()
        except SkillError as exc:
            error_code = exc.code
            if exc.code in (codes.BASE_HOLD_UNAVAILABLE,
                            codes.BASE_NOT_STILL):
                self._event("arm.base_hold_timeout", {
                    "kind": kind, "error_code": exc.code,
                    "detail": exc.detail})
            elif exc.code == codes.BASE_MOVED:
                self._event("arm.base_moved", {
                    "kind": kind, "error_code": exc.code,
                    "detail": exc.detail})
            raise
        except Exception:
            error_code = "ARM_MOTION_ERROR"
            raise
        finally:
            with self._state_lock:
                self._moving = False
                max_speed = self._max_speed
                max_yaw_rate = self._max_yaw_rate
            self._publish_active(False)
            self._stop_heartbeat()
            self._event("arm.motion_end", {
                "kind": kind,
                "elapsed_s": round(time.monotonic() - started, 3),
                "hold_ms": round(hold_ms, 1),
                "max_speed": round(max_speed, 4),
                "max_yaw_rate": round(max_yaw_rate, 4),
                "error_code": error_code})
            self._lock.release()
