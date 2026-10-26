#!/usr/bin/env python3
"""Start CHAMP for one exp6 robot after its URDF/controller_manager are ready.

This node keeps the exp6 runtime_monitor contract intact: it publishes
``wbc/status`` (legacy topic name, now backed by CHAMP) and
``locomotion/ready``.  It never uses ground-truth odometry.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from exp6_common import EventLogger, make_run_id
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


class ChampSupervisor(Node):
    def __init__(self) -> None:
        super().__init__("champ_supervisor")
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("urdf_topic", "robot_description")
        self.declare_parameter("controller_manager", "controller_manager")
        self.declare_parameter(
            "controllers",
            ["joint_state_broadcaster", "go2_piper_pd_controller",
             "arm_position_controller"])
        self.declare_parameter("gait_config", "")
        self.declare_parameter("joints_map", "")
        self.declare_parameter("links_map", "")
        self.declare_parameter("logs_dir", "logs")
        self.declare_parameter("run_id", "")
        self.declare_parameter("ready_topic", "locomotion/ready")
        self.declare_parameter("status_topic", "wbc/status")
        self.declare_parameter("locomotion_status_topic", "locomotion/status")
        self.declare_parameter("enabled_topic", "wbc/locomotion_enabled")
        self.declare_parameter("command_topic", "cmd_vel_champ")
        self.declare_parameter(
            "joint_controller_topic", "champ/joint_trajectory")
        self.declare_parameter("command_threshold", 0.01)
        self.declare_parameter("command_idle_s", 0.5)
        self.declare_parameter("champ_executable", "quadruped_controller_node")
        self.declare_parameter("loop_rate", 100.0)
        self.declare_parameter("champ_start_delay_s", 0.0)

        self.robot_id = str(self.get_parameter("robot_id").value)
        self.urdf = ""
        self.cm_ready = False
        self.cm_ready_since = None
        self.ready = False
        self.state = "BOOTING"
        self.state_reason = ""
        self.ready_published = False
        self.last_published_state = ""
        self.command_active = False
        self.command_started_at = 0.0
        self.last_nonzero_cmd_at: float | None = None
        self.proc: subprocess.Popen | None = None
        self.params_path: Path | None = None
        self.list_future = None
        self.last_status = 0.0

        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.logs_dir = Path(str(self.get_parameter("logs_dir").value))
        self.champ_dir = self.logs_dir / self.run_id / self.robot_id / "champ"
        self.champ_dir.mkdir(parents=True, exist_ok=True)
        self.logger = EventLogger(
            run_id=self.run_id,
            robot_id=self.robot_id,
            node="exp6_locomotion",
            clock=self.get_clock(),
            logs_dir=str(self.logs_dir),
            async_write=True,
        )

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            String, str(self.get_parameter("urdf_topic").value),
            self._urdf_cb, latched)
        self.create_subscription(
            Bool, str(self.get_parameter("enabled_topic").value),
            self._enabled_cb, 10)
        self.create_subscription(
            Twist, str(self.get_parameter("command_topic").value),
            self._command_cb, 20)
        self.ready_pub = self.create_publisher(
            Bool, str(self.get_parameter("ready_topic").value), 10)
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10)
        self.loco_status_pub = self.create_publisher(
            String,
            str(self.get_parameter("locomotion_status_topic").value), 10)
        self.list_client = self.create_client(
            ListControllers,
            str(self.get_parameter("controller_manager").value)
            + "/list_controllers")
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"champ supervisor for {self.robot_id}; logs={self.champ_dir}")
        self.context.on_shutdown(self._stop_proc)

    def _urdf_cb(self, msg: String) -> None:
        if not self.urdf:
            self.urdf = msg.data
            self.get_logger().info(
                f"received robot_description ({len(self.urdf)} bytes)")

    def _enabled_cb(self, _msg: Bool) -> None:
        return

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _command_cb(self, msg: Twist) -> None:
        threshold = float(self.get_parameter("command_threshold").value)
        active = (
            abs(msg.linear.x) > threshold
            or abs(msg.linear.y) > threshold
            or abs(msg.angular.z) > threshold)
        now = self._now()
        if active:
            self.last_nonzero_cmd_at = now
            if self.ready and not self.command_active:
                self.command_active = True
                self.command_started_at = now
                self.logger.event(
                    "locomotion.command", level="INFO", critical=False,
                    data={
                        "linear_x": round(float(msg.linear.x), 3),
                        "linear_y": round(float(msg.linear.y), 3),
                        "angular_z": round(float(msg.angular.z), 3),
                    })

    def _finish_command(self, outcome: str,
                        error_code: str = "") -> None:
        if not self.command_active:
            return
        duration = max(0.0, self._now() - self.command_started_at)
        self.command_active = False
        self.logger.event(
            "locomotion.result", level="INFO" if outcome == "stopped" else "WARN",
            critical=True, error_code=error_code,
            data={"outcome": outcome, "duration_s": round(duration, 3)})

    def _set_state(self, state: str, reason: str = "") -> None:
        if state != self.state:
            self.state = state
        self.state_reason = reason

    def _tick(self) -> None:
        self._publish_status()
        if self.proc is not None and self.proc.poll() is not None:
            self.get_logger().error("CHAMP exited; retrying when ready")
            self._finish_command("fault", "LOCO_FAULT")
            self._set_state("FAULT", "champ_process_exited")
            self.proc = None
            self.ready = False
        if self.ready:
            return
        if not self.urdf:
            return
        if not self.cm_ready:
            if self.list_future is not None and not self.list_future.done():
                return
            if not self.list_client.service_is_ready():
                return
            self.list_future = self.list_client.call_async(
                ListControllers.Request())
            self.list_future.add_done_callback(self._controllers_cb)
            return
        delay = float(self.get_parameter("champ_start_delay_s").value)
        if self.cm_ready and self.cm_ready_since is None:
            self.cm_ready_since = self.get_clock().now()
        if (self.cm_ready and self.cm_ready_since is not None and delay > 0.0
                and (self.get_clock().now() - self.cm_ready_since).nanoseconds
                / 1e9 < delay):
            return
        if self.proc is None:
            self._start_champ()

    def _controllers_cb(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"list_controllers failed: {exc}")
            return
        expected = set(self.get_parameter("controllers").value)
        states = {c.name: c.state for c in response.controller}
        self.cm_ready = all(states.get(name) == "active" for name in expected)
        if self.cm_ready:
            self.get_logger().info(
                "controllers active: " + ", ".join(sorted(expected)))

    def _gait(self) -> dict:
        config_path = Path(str(self.get_parameter("gait_config").value))
        data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        gait = data["champ"]["gait"]
        return {
            "max_linear_velocity_x": float(gait["max_linear_x"]),
            "max_linear_velocity_y": float(gait["max_linear_y"]),
            "max_angular_velocity_z": float(gait["max_angular_z"]),
            "stance_duration": float(gait["stance_duration"]),
            "swing_height": float(gait["swing_height"]),
            "swing_duration": float(gait["swing_duration"]),
            "stance_depth": float(gait["stance_depth"]),
            "nominal_height": float(gait["walking_height"]),
            "com_x_translation": float(gait["com_x_translation"]),
            "com_y_translation": float(gait["com_y_translation"]),
            "phase_offsets": [float(v) for v in gait["phase_offsets"]],
            "adaptive_stance": bool(gait["adaptive_stance"]),
            "target_step_length": float(gait["target_step_length"]),
            "min_stance_duration": float(gait["min_stance_duration"]),
            "max_stance_duration": float(gait["max_stance_duration"]),
            "stance_width_offset": float(gait["stance_width_offset"]),
            "command_linear_scale": float(gait["command_linear_scale"]),
            "knee_orientation": str(gait["knee_orientation"]),
            "odom_scaler": float(gait["odom_scaler"]),
        }

    def _mapping(self, path_value: str, key: str) -> dict:
        path = Path(path_value)
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        return dict(data["/**"]["ros__parameters"][key])

    def _start_champ(self) -> None:
        try:
            gait = self._gait()
            joints_map = self._mapping(
                str(self.get_parameter("joints_map").value), "joints_map")
            links_map = self._mapping(
                str(self.get_parameter("links_map").value), "links_map")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"cannot build CHAMP params: {exc}")
            return
        params = {
            "/**": {
                "ros__parameters": {
                    "use_sim_time": True,
                    "gazebo": True,
                    "publish_joint_control": True,
                    "publish_joint_states": False,
                    "publish_foot_contacts": False,
                    "joint_controller_topic": str(
                        self.get_parameter("joint_controller_topic").value),
                    "loop_rate": float(self.get_parameter("loop_rate").value),
                    "urdf": self.urdf,
                    "gait": gait,
                    "joints_map": joints_map,
                    "links_map": links_map,
                }
            }
        }
        self.params_path = self.champ_dir / f"{self.robot_id}_champ_params.yaml"
        self.params_path.write_text(
            yaml.safe_dump(params, sort_keys=False), encoding="utf-8")
        namespace = self.get_namespace().strip("/") or self.robot_id
        log_path = self.champ_dir / f"{self.robot_id}_champ.log"
        command = [
            "ros2", "run", "champ_base",
            str(self.get_parameter("champ_executable").value),
            "--ros-args",
            "--params-file", str(self.params_path),
            "-r", f"__ns:=/{namespace}",
            "-r", "cmd_vel/smooth:=cmd_vel_champ",
        ]
        self.get_logger().info("starting " + " ".join(command))
        self._set_state("STARTING", "launching_champ")
        log = log_path.open("ab")
        self.proc = subprocess.Popen(
            command, stdout=log, stderr=log, start_new_session=True)
        time.sleep(0.5)
        if self.proc.poll() is not None:
            self.get_logger().error(
                f"CHAMP exited immediately; see {log_path}")
            self._set_state("FAULT", "champ_exited_immediately")
            return
        self.ready = True
        self._set_state("READY", "champ_started")
        self.get_logger().info(f"CHAMP started pid={self.proc.pid}")

    def _publish_status(self) -> None:
        idle_s = float(self.get_parameter("command_idle_s").value)
        if (self.command_active and self.last_nonzero_cmd_at is not None
                and self._now() - self.last_nonzero_cmd_at > idle_s):
            self._finish_command("stopped")

        if self.ready:
            if self.command_active:
                display_state = "TURNING"
            else:
                display_state = "STANDING"
        else:
            display_state = self.state

        if self.ready and not self.ready_published:
            self.ready_published = True
            self.logger.event(
                "locomotion.ready", level="INFO", critical=True,
                data={"controller": "champ", "state": display_state})
        elif not self.ready:
            self.ready_published = False

        if display_state != self.last_published_state:
            previous = self.last_published_state
            self.last_published_state = display_state
            self.logger.event(
                "locomotion.status",
                level="WARN" if display_state == "FAULT" else "INFO",
                critical=display_state == "FAULT",
                state_from=previous, state_to=display_state,
                data={"ready": self.ready, "controller": "champ",
                      "reason": self.state_reason})

        self.ready_pub.publish(Bool(data=self.ready))
        status = {
            "ready": self.ready,
            "state": display_state,
            "controller": "champ",
            "robot_id": self.robot_id,
        }
        payload = json.dumps(status)
        self.status_pub.publish(String(data=payload))
        self.loco_status_pub.publish(String(data=payload))

    def _stop_proc(self) -> None:
        self._finish_command("stopped")
        if self.proc is not None and self.proc.poll() is None:
            self.get_logger().info(f"stopping CHAMP pid={self.proc.pid}")
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def main() -> int:
    rclpy.init()
    node = ChampSupervisor()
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
