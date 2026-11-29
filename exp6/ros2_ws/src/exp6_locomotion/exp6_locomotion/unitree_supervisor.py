#!/usr/bin/env python3
"""Start the A1 native non-RL controller after ros2_control is ready.

``unitree_guide/junior_ctrl`` is the model-based A1 controller.  Its FSM starts
in ``move_base`` and consumes ``/robotN/cmd_vel``; RL is not built.  This
supervisor keeps the exp6 readiness/status contract used by the navigation
monitor and publishes FAULT if the controller process exits.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from exp6_common import EventLogger, make_run_id
from rclpy.node import Node
from std_msgs.msg import Bool, String

DEFAULT_CONTROLLERS = [
    "joint_state_broadcaster",
    "FL_hip_controller", "FL_thigh_controller", "FL_calf_controller",
    "FR_hip_controller", "FR_thigh_controller", "FR_calf_controller",
    "RL_hip_controller", "RL_thigh_controller", "RL_calf_controller",
    "RR_hip_controller", "RR_thigh_controller", "RR_calf_controller",
    "arm_position_controller", "gripper_position_controller",
]


class UnitreeSupervisor(Node):
    def __init__(self) -> None:
        super().__init__("unitree_supervisor")
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("namespace", "/robot1")
        self.declare_parameter("robot_name", "")
        self.declare_parameter("controller_manager", "/robot1/controller_manager")
        self.declare_parameter("controllers", DEFAULT_CONTROLLERS)
        self.declare_parameter("ready_topic", "locomotion/ready")
        self.declare_parameter("status_topic", "wbc/status")
        self.declare_parameter("locomotion_status_topic", "locomotion/status")
        self.declare_parameter("logs_dir", "logs")
        self.declare_parameter("run_id", "")
        self.declare_parameter("start_delay_s", 0.0)
        self.declare_parameter("controller_timeout_s", 180.0)
        self.declare_parameter("robot_mass_kg", 0.0)
        self.declare_parameter("gait_backend", "trot")
        self.declare_parameter("rl_policy", "plane")
        self.declare_parameter("guide_state_topic", "unitree_guide/state")
        self.declare_parameter("guide_timeout_s", 1.0)
        self.declare_parameter("guide_min_height_m", 0.25)
        self.declare_parameter("guide_max_tilt_deg", 20.0)
        self.declare_parameter("guide_fault_height_m", 0.20)
        self.declare_parameter("guide_fault_tilt_deg", 30.0)
        self.declare_parameter("stair_mode_topic", "locomotion/stair_mode")
        self.declare_parameter("stair_timeout_s", 2.0)
        self.declare_parameter("stair_min_height_m", 0.15)
        self.declare_parameter("stair_max_tilt_deg", 35.0)
        self.declare_parameter("stair_fault_height_m", 0.10)
        self.declare_parameter("stair_fault_tilt_deg", 50.0)

        self.robot_id = str(self.get_parameter("robot_id").value)
        self.namespace = "/" + str(
            self.get_parameter("namespace").value).strip("/")
        self.robot_name = str(
            self.get_parameter("robot_name").value) or self.robot_id
        self.controller_manager = str(
            self.get_parameter("controller_manager").value)
        self.expected = list(self.get_parameter("controllers").value)
        self.timeout_s = float(
            self.get_parameter("controller_timeout_s").value)
        self.start_delay_s = float(
            self.get_parameter("start_delay_s").value)
        self.robot_mass_kg = float(
            self.get_parameter("robot_mass_kg").value)
        self.gait_backend = str(
            self.get_parameter("gait_backend").value).strip().lower()
        if self.gait_backend not in ("trot", "rl"):
            self.get_logger().warn(
                f"unknown gait_backend={self.gait_backend}; using trot")
            self.gait_backend = "trot"
        self.rl_policy = str(
            self.get_parameter("rl_policy").value).strip().lower()
        if self.rl_policy not in ("plane", "stair"):
            self.rl_policy = "plane"
        self.guide_timeout_s = float(
            self.get_parameter("guide_timeout_s").value)
        self.guide_min_height = float(
            self.get_parameter("guide_min_height_m").value)
        self.guide_max_tilt = math.radians(float(
            self.get_parameter("guide_max_tilt_deg").value))
        self.guide_fault_height = float(
            self.get_parameter("guide_fault_height_m").value)
        self.guide_fault_tilt = math.radians(float(
            self.get_parameter("guide_fault_tilt_deg").value))
        self.stair_timeout_s = float(
            self.get_parameter("stair_timeout_s").value)
        self.stair_min_height = float(
            self.get_parameter("stair_min_height_m").value)
        self.stair_max_tilt = math.radians(float(
            self.get_parameter("stair_max_tilt_deg").value))
        self.stair_fault_height = float(
            self.get_parameter("stair_fault_height_m").value)
        self.stair_fault_tilt = math.radians(float(
            self.get_parameter("stair_fault_tilt_deg").value))
        self.stair_mode = False
        self.stair_mode_time: float | None = None
        self.started_at = time.monotonic()

        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.logs_dir = Path(str(self.get_parameter("logs_dir").value))
        self.log_dir = self.logs_dir / self.run_id / self.robot_id
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.log_file = self.log_dir / "unitree_guide.log"
        self.logger = EventLogger(
            run_id=self.run_id, robot_id=self.robot_id,
            node="exp6_locomotion", clock=self.get_clock(),
            logs_dir=str(self.logs_dir), async_write=True)

        self.proc: subprocess.Popen | None = None
        self.ready = False
        self.state = "BOOTING"
        self.reason = ""
        self.last_status = 0.0
        self.ready_published = False
        self.list_client = self.create_client(
            ListControllers, self.controller_manager + "/list_controllers")
        self.list_future = None
        self.controllers_ready = False
        self.guide_state: dict = {}
        self.guide_state_time: float | None = None
        self.ready_pub = self.create_publisher(
            Bool, str(self.get_parameter("ready_topic").value), 10)
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10)
        self.loco_status_pub = self.create_publisher(
            String, str(self.get_parameter("locomotion_status_topic").value), 10)
        self.create_subscription(
            String, str(self.get_parameter("guide_state_topic").value),
            self._guide_state_cb, 10)
        self.create_subscription(
            Bool, str(self.get_parameter("stair_mode_topic").value),
            self._stair_mode_cb, 10)
        self.create_timer(0.5, self._tick)
        self.context.on_shutdown(self._stop_proc)
        self.get_logger().info(
            f"unitree supervisor for {self.robot_id}; "
            f"controller_manager={self.controller_manager}")

    def _controllers_cb(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"list_controllers failed: {exc}")
            return
        states = {c.name: c.state for c in response.controller}
        missing = [name for name in self.expected
                   if states.get(name) != "active"]
        if not missing:
            self.controllers_ready = True
            self.get_logger().info("all leg/arm controllers active")
        else:
            self.get_logger().info(
                f"waiting for controllers: {','.join(missing[:6])}"
                + ("..." if len(missing) > 6 else ""))

    def _start(self) -> None:
        if self.proc is not None:
            return
        if time.monotonic() - self.started_at < self.start_delay_s:
            return
        command = [
            "ros2", "run", "unitree_guide", "junior_ctrl",
            "--ros-args",
            "-r", f"__ns:={self.namespace}",
            "-p", f"robot_name:={self.robot_name}",
            "-p", f"rl_policy:={self.rl_policy}",
            "-p", "rl_command_source:=cmd_vel",
            "-p", f"rl_enabled:={str(self.gait_backend == 'rl').lower()}",
        ]
        log = self.log_file.open("ab")
        env = dict(os.environ)
        if self.gait_backend == "rl":
            env["EXP6_RL_GAIT"] = "1"
            env["EXP6_NS"] = self.namespace
        else:
            env.pop("EXP6_RL_GAIT", None)
            env.pop("EXP6_NS", None)
        if self.robot_mass_kg > 0.0:
            env["EXP6_ROBOT_MASS"] = f"{self.robot_mass_kg:.4f}"
        self.proc = subprocess.Popen(
            command, stdout=log, stderr=log, start_new_session=True, env=env)
        time.sleep(0.5)
        if self.proc.poll() is not None:
            self.state = "FAULT"
            self.reason = "junior_ctrl_exited_immediately"
            self.get_logger().error(
                f"junior_ctrl exited immediately; see {self.log_file}")
            return
        self.state = "STARTING"
        self.reason = "junior_ctrl_started"
        self.ready = False
        self.get_logger().info(
            f"junior_ctrl started pid={self.proc.pid}; log={self.log_file}")

    def _guide_state_cb(self, msg: String) -> None:
        try:
            self.guide_state = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.guide_state_time = time.monotonic()

    def _stair_mode_cb(self, msg: Bool) -> None:
        if bool(msg.data) != self.stair_mode:
            self.get_logger().info(
                f"stair_mode={'on' if msg.data else 'off'}")
        self.stair_mode = bool(msg.data)
        self.stair_mode_time = time.monotonic()

    def _guide_health(self) -> tuple[bool, str, bool]:
        """Return (ready, reason, fault) from the controller's own state."""
        now = time.monotonic()
        if (self.guide_state_time is None
                or now - self.guide_state_time > self.guide_timeout_s):
            return False, "guide_state_stale", False
        state = self.guide_state
        try:
            est_z = float(state.get("est_z", 0.0))
            roll = abs(float(state.get("roll", 0.0)))
            pitch = abs(float(state.get("pitch", 0.0)))
        except (TypeError, ValueError):
            return False, "guide_state_invalid", False
        guard = bool(state.get("height_guard", False))
        fsm = str(state.get("fsm", "")).strip().lower()
        tilt = max(roll, pitch)
        stair = bool(
            self.stair_mode and self.stair_mode_time is not None
            and now - self.stair_mode_time <= self.stair_timeout_s)
        min_height = self.stair_min_height if stair else self.guide_min_height
        max_tilt = self.stair_max_tilt if stair else self.guide_max_tilt
        fault_height = (self.stair_fault_height if stair
                        else self.guide_fault_height)
        fault_tilt = (self.stair_fault_tilt if stair
                      else self.guide_fault_tilt)
        mode = "stair" if stair else "flat"
        if guard or est_z < fault_height or tilt > fault_tilt:
            return (False,
                    f"guide_fault[{mode}] guard={guard} z={est_z:.3f} "
                    f"tilt={tilt:.3f}",
                    True)
        if fsm not in ("fixed stand", "trotting", "rl"):
            return False, f"guide_fsm={fsm}", False
        if est_z < min_height:
            return False, f"guide_z[{mode}]={est_z:.3f}", False
        if tilt > max_tilt:
            return False, f"guide_tilt[{mode}]={tilt:.3f}", False
        return True, "ok", False

    def _tick(self) -> None:
        if self.proc is not None and self.proc.poll() is not None:
            self.get_logger().error("junior_ctrl exited; FAULT")
            self.proc = None
            self.ready = False
            self.state = "FAULT"
            self.reason = "junior_ctrl_exited"
            self.logger.event(
                "locomotion.fault", level="ERROR", critical=True,
                error_code="LOCO_FAULT",
                data={"reason": self.reason})

        if self.proc is None and not self.controllers_ready:
            if self.list_future is not None and not self.list_future.done():
                return
            if not self.list_client.service_is_ready():
                return
            self.list_future = self.list_client.call_async(
                ListControllers.Request())
            self.list_future.add_done_callback(self._controllers_cb)
            return
        if self.proc is None and self.controllers_ready:
            if time.monotonic() - self.started_at > self.timeout_s:
                self.state = "FAULT"
                self.reason = "controller_timeout"
                return
            self._start()
            return

        if self.proc is not None:
            guide_ok, guide_reason, guide_fault = self._guide_health()
            if guide_fault:
                if self.state != "FAULT" or self.ready:
                    self.get_logger().error(
                        f"locomotion FAULT: {guide_reason}")
                    self.logger.event(
                        "locomotion.fault", level="ERROR", critical=True,
                        error_code="LOCO_FAULT",
                        data={"reason": guide_reason})
                self.ready = False
                self.state = "FAULT"
                self.reason = guide_reason
            elif guide_ok:
                if not self.ready:
                    self.get_logger().info(
                        f"locomotion ready: {guide_reason}")
                self.ready = True
                self.state = "READY"
                self.reason = "guide_ready"
            else:
                self.ready = False
                self.state = "DEGRADED"
                self.reason = guide_reason

        if self.proc is not None and self.ready and not self.ready_published:
            self.ready_published = True
            self.logger.event(
                "locomotion.ready", level="INFO", critical=True,
                data={"controller": "unitree_guide",
                      "state": self.state})

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_status >= 1.0:
            self.last_status = now
            self.ready_pub.publish(Bool(data=self.ready))
            payload = json.dumps({
                "ready": self.ready,
                "state": self.state,
                "controller": "unitree_guide",
                "gait": self.gait_backend,
                "rl_policy": self.rl_policy if self.gait_backend == "rl" else "",
                "robot_id": self.robot_id,
                "reason": self.reason,
            })
            self.status_pub.publish(String(data=payload))
            self.loco_status_pub.publish(String(data=payload))

    def _stop_proc(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.get_logger().info(f"stopping junior_ctrl pid={self.proc.pid}")
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def main() -> int:
    rclpy.init()
    node = UnitreeSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_proc()
        node.logger.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
