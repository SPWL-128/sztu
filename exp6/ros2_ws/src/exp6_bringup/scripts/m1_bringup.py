#!/usr/bin/env python3
"""Bring-up supervisor: spawn layout + namespaced robots, hold pose."""

from __future__ import annotations

import math
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback
import xml.etree.ElementTree as ET

import json

import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)
from exp6_common import EventLogger, make_run_id
from gazebo_msgs.srv import GetEntityState, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray
from unitree_legged_msgs.msg import MotorCmd
from std_srvs.srv import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml


def _yaw_pose(values: list[float]) -> Pose:
    x, y, z, yaw = (float(value) for value in values)
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def _model_xml(path: Path, entity: str) -> str:
    tree = ET.parse(path)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        raise RuntimeError(f"{path} has no <model>")
    model.set("name", entity)
    return ET.tostring(root, encoding="unicode")


class M1Bringup(Node):
    def __init__(self) -> None:
        super().__init__(
            "exp6_bringup",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        config_dir = Path(os.environ.get("EXP6_CONFIG", Path.cwd() / "config"))
        self.declare_parameter("layout", str(config_dir / "world_layout.yaml"))
        self.declare_parameter("robots", str(config_dir / "robots.yaml"))
        self.declare_parameter("bringup_config", str(config_dir / "bringup.yaml"))
        self.declare_parameter("profile", "demo")
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("seed", 7)
        self.declare_parameter("robot_filter", "")
        self.declare_parameter("spawn_overrides", "")
        self.declare_parameter("models_dir", os.environ.get("EXP6_MODELS", str(Path(os.environ.get("EXP6_ROOT", Path.cwd())) / "assets" / "models")))
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", str(Path.cwd() / "logs")))

        self.layout_path = Path(self.get_parameter("layout").value)
        self.robots_path = Path(self.get_parameter("robots").value)
        self.bringup_path = Path(self.get_parameter("bringup_config").value)
        self.models_dir = Path(self.get_parameter("models_dir").value)
        self.logs_dir = Path(self.get_parameter("logs_dir").value)
        self.run_id = self.get_parameter("run_id").value or make_run_id()
        self.seed = int(self.get_parameter("seed").value)
        self.logger = EventLogger(
            run_id=self.run_id,
            robot_id="fleet",
            node="exp6_bringup",
            clock=self.get_clock(),
            logs_dir=self.logs_dir,
            test_id=self.get_parameter("test_id").value,
            case=self.get_parameter("case").value,
            seed=self.seed,
        )
        self._service_clients: dict[str, object] = {}
        self.arm_publishers: dict[str, object] = {}
        self.gripper_publishers: dict[str, object] = {}
        self.rsp_processes: list[subprocess.Popen] = []
        self.entities: list[str] = []
        self.active_controllers: list[str] = []
        self.startup_pose_path: Path | None = None

    def _client(self, srv_type, name: str, timeout: float):
        if name not in self._service_clients:
            client = self.create_client(srv_type, name)
            if not client.wait_for_service(timeout_sec=timeout):
                raise TimeoutError(f"service not available: {name}")
            self._service_clients[name] = client
        return self._service_clients[name]

    def _call(self, client, request, timeout: float = 10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f"service call timed out: {getattr(client, 'srv_name', '?')}")
        result = future.result()
        if result is None:
            raise RuntimeError(f"service returned None: {getattr(client, 'srv_name', '?')}")
        return result

    def spawn(self, entity: str, model_path: Path, pose_values: list[float],
              namespace: str = "", timeout: float = 20.0) -> None:
        client = self._client(SpawnEntity, "/spawn_entity", timeout)
        request = SpawnEntity.Request()
        request.name = entity
        request.xml = _model_xml(model_path, entity)
        # The SDF's plugin <ros><namespace> is authoritative.  Passing a
        # robot_namespace here would prefix it a second time.
        request.robot_namespace = ""
        request.reference_frame = "world"
        request.initial_pose = _yaw_pose(pose_values)
        result = self._call(client, request, timeout=timeout)
        if not result.success:
            raise RuntimeError(f"spawn {entity} failed: {result.status_message}")
        self.entities.append(entity)
        self.get_logger().info(f"spawned {entity} ({model_path.name})")

    def entity_state(self, entity: str):
        client = self._client(GetEntityState, "/gazebo/get_entity_state", 10.0)
        request = GetEntityState.Request()
        request.name = entity
        request.reference_frame = "world"
        return self._call(client, request, timeout=10.0)

    def _pause(self) -> str:
        last_error = None
        for _attempt in range(3):
            for name in ("/pause_physics", "/gazebo/pause_physics"):
                client = self.create_client(Empty, name)
                if not client.wait_for_service(timeout_sec=2.0):
                    continue
                try:
                    self._call(client, Empty.Request(), timeout=10.0)
                except (TimeoutError, RuntimeError) as exc:
                    last_error = exc
                    self.get_logger().warn(f"pause via {name} failed: {exc}")
                    continue
                self.get_logger().info(f"paused via {name}")
                return name
            time.sleep(1.0)
        self.get_logger().warn(
            "pause_physics unavailable or timed out "
            f"({last_error}); continuing because gzserver starts paused")
        return ""

    def _unpause(self, services: list[str]) -> str:
        last_error = None
        for _attempt in range(3):
            for name in services:
                client = self.create_client(Empty, name)
                if not client.wait_for_service(timeout_sec=2.0):
                    continue
                try:
                    self._call(client, Empty.Request(), timeout=10.0)
                except (TimeoutError, RuntimeError) as exc:
                    last_error = exc
                    self.get_logger().warn(f"unpause via {name} failed: {exc}")
                    continue
                self.get_logger().info(f"unpaused via {name}")
                return name
            time.sleep(1.0)
        raise RuntimeError(f"no unpause service among {services}: {last_error}")

    def wait_clock_advance(self, min_delta_s: float = 0.5,
                           timeout_s: float = 10.0) -> None:
        start = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            current = self.get_clock().now().nanoseconds
            if current - start >= int(min_delta_s * 1.0e9):
                return
        raise RuntimeError(
            f"sim clock did not advance {min_delta_s:.1f}s within {timeout_s:.0f}s "
            "after unpause (check /clock and Gazebo pause state)")

    def prepare_controllers(self, robot: dict, controllers: list[str],
                            timeout: float) -> None:
        base = f"/{robot['id']}/controller_manager"
        load_client = self._client(LoadController, f"{base}/load_controller", timeout)
        configure_client = self._client(
            ConfigureController, f"{base}/configure_controller", timeout)
        list_client = self._client(ListControllers, f"{base}/list_controllers", timeout)

        for name in controllers:
            request = LoadController.Request()
            request.name = name
            result = self._call(load_client, request, timeout=15.0)
            if not result.ok:
                self.get_logger().warn(f"{robot['id']}: load {name} returned false")

        states = self._controller_states(list_client)
        missing = [name for name in controllers if name not in states]
        if missing:
            raise RuntimeError(f"{robot['id']}: controllers not loaded: {missing}")

        for name in controllers:
            if states.get(name) == "unconfigured":
                request = ConfigureController.Request()
                request.name = name
                result = self._call(configure_client, request, timeout=15.0)
                if not result.ok:
                    self.get_logger().warn(
                        f"{robot['id']}: configure {name} returned false")

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            states = self._controller_states(list_client)
            if all(states.get(name) in {"inactive", "active"} for name in controllers):
                self.get_logger().info(f"{robot['id']}: controllers configured")
                return
            time.sleep(0.2)
        raise RuntimeError(f"{robot['id']}: controllers not configured: {states}")

    def activate_controllers(self, robot: dict, controllers: list[str],
                             timeout: float) -> None:
        base = f"/{robot['id']}/controller_manager"
        switch_client = self._client(SwitchController, f"{base}/switch_controller", timeout)
        list_client = self._client(ListControllers, f"{base}/list_controllers", timeout)
        states = self._controller_states(list_client)
        to_activate = [name for name in controllers if states.get(name) != "active"]
        if to_activate:
            request = SwitchController.Request()
            request.activate_controllers = to_activate
            request.deactivate_controllers = []
            request.strictness = 2
            request.activate_asap = False
            request.timeout.sec = 10
            request.timeout.nanosec = 0
            result = self._call(switch_client, request, timeout=15.0)
            if not result.ok:
                raise RuntimeError(f"{robot['id']}: switch_controller failed")

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            states = self._controller_states(list_client)
            if all(states.get(name) == "active" for name in controllers):
                self.active_controllers.extend(f"{robot['id']}:{name}" for name in controllers)
                self.get_logger().info(f"{robot['id']}: controllers active {controllers}")
                return
            time.sleep(0.2)
        raise RuntimeError(f"{robot['id']}: controllers not active: {states}")

    def _controller_states(self, list_client) -> dict[str, str]:
        result = self._call(list_client, ListControllers.Request(), timeout=10.0)
        return {item.name: item.state for item in result.controller}

    def hold_arm(self, robot: dict, positions: list[float], rate_hz: float,
                 duration_s: float) -> None:
        topic = f"/{robot['id']}/arm_position_controller/commands"
        publisher = self.create_publisher(Float64MultiArray, topic, 10)
        message = Float64MultiArray()
        message.data = [float(value) for value in positions]
        deadline = time.monotonic() + duration_s
        period = 1.0 / max(rate_hz, 0.1)
        while time.monotonic() < deadline:
            publisher.publish(message)
            time.sleep(period)
        self.arm_publishers[robot["id"]] = publisher
        self.get_logger().info(f"{robot['id']}: arm hold published to {topic}")

    def hold_gripper(self, robot: dict, positions: list[float],
                     duration_s: float) -> None:
        topic = f"/{robot['id']}/gripper_position_controller/commands"
        publisher = self.create_publisher(Float64MultiArray, topic, 10)
        message = Float64MultiArray()
        message.data = [float(value) for value in positions]
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            publisher.publish(message)
            time.sleep(0.1)
        self.gripper_publishers[robot["id"]] = publisher
        self.get_logger().info(
            f"{robot['id']}: gripper hold published to {topic}")

    def hold_legs(self, robot: dict, positions: list[float],
                  rate_hz: float, duration_s: float) -> None:
        topic = f"/{robot['id']}/leg_position_controller/commands"
        publisher = self.create_publisher(Float64MultiArray, topic, 10)
        message = Float64MultiArray()
        message.data = [float(value) for value in positions]
        deadline = time.monotonic() + duration_s
        period = 1.0 / max(rate_hz, 0.1)
        while time.monotonic() < deadline:
            publisher.publish(message)
            time.sleep(period)
        self.get_logger().info(f"{robot['id']}: leg hold published to {topic}")

    def _startup_arm_positions(self) -> list[float] | None:
        description = Path(get_package_share_directory("a1_vx300_description"))
        pose_path = self.startup_pose_path or (description / "config" / "startup_pose.json")
        if not pose_path.is_file():
            return None
        pose = json.loads(pose_path.read_text(encoding="utf-8"))
        order = ["waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate",
                 "gripper"]
        if any(name not in pose for name in order):
            return None
        return [float(pose[name]) for name in order]

    def hold_all(self, robot: dict, leg_positions: list[float],
                 arm_positions: list[float], gripper_positions: list[float],
                 duration_s: float, rate_hz: float = 50.0,
                 arm_ramp_s: float = 0.0) -> None:
        """Publish every hold target together so no controller starts at zero.

        ``arm_ramp_s`` > 0 interpolates the arm from the spawn pose to the
        target instead of commanding the target in one step.
        """
        messages = []
        arm_topic = f"/{robot['id']}/arm_position_controller/commands"
        arm_msg = Float64MultiArray()
        target = [float(value) for value in arm_positions]
        ramp_from = None
        if arm_ramp_s > 0.0:
            startup = self._startup_arm_positions()
            if startup is not None and len(startup) == len(target):
                ramp_from = startup
        arm_msg.data = list(target)
        messages.append((
            self.create_publisher(Float64MultiArray, arm_topic, 10), arm_msg))
        gripper_topic = f"/{robot['id']}/gripper_position_controller/commands"
        gripper_msg = Float64MultiArray()
        gripper_msg.data = [float(value) for value in gripper_positions]
        messages.append((
            self.create_publisher(Float64MultiArray, gripper_topic, 10),
            gripper_msg))
        if leg_positions:
            order = [
                "FL_hip", "FL_thigh", "FL_calf",
                "FR_hip", "FR_thigh", "FR_calf",
                "RL_hip", "RL_thigh", "RL_calf",
                "RR_hip", "RR_thigh", "RR_calf",
            ]
            gains = {"hip": (180.0, 8.0), "thigh": (180.0, 8.0),
                     "calf": (300.0, 15.0)}
            for index, name in enumerate(order):
                joint = name.split("_")[1]
                motor = MotorCmd()
                motor.mode = 10
                motor.q = float(leg_positions[index])
                motor.dq = 0.0
                motor.kp = gains[joint][0]
                motor.kd = gains[joint][1]
                motor.tau = 0.0
                topic = f"/{robot['id']}/{name}_controller/command"
                messages.append((
                    self.create_publisher(MotorCmd, topic, 10), motor))
        deadline = time.monotonic() + duration_s
        period = 1.0 / max(rate_hz, 0.1)
        start_time = time.monotonic()
        while time.monotonic() < deadline:
            if ramp_from is not None:
                frac = min(1.0, (time.monotonic() - start_time) / arm_ramp_s)
                arm_msg.data = [
                    origin + (goal - origin) * frac
                    for origin, goal in zip(ramp_from, target)
                ]
            for publisher, message in messages:
                publisher.publish(message)
            time.sleep(period)
        self.get_logger().info(
            f"{robot['id']}: hold published to legs/arm/gripper")

    def _leg_hold_positions(self) -> list[float]:
        description = Path(get_package_share_directory("a1_vx300_description"))
        pose_path = self.startup_pose_path or (
            description / "config" / "startup_pose.json")
        pose = json.loads(pose_path.read_text(encoding="utf-8"))
        order = [
            "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
            "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
            "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
            "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        ]
        return [float(pose[name]) for name in order]

    def _spawn_layout(self, layout: dict, config: dict) -> None:
        # An explicit empty ``layout_floors`` means "no layout" (stair test);
        # omitting the key keeps the historical "all floors" behaviour.
        has_floor_filter = "layout_floors" in config
        wanted = {str(item) for item in (config.get("layout_floors") or [])}
        if has_floor_filter:
            floors = [
                floor for floor in (layout.get("floors") or [])
                if floor["id"] in wanted
            ]
            if len(floors) != len(wanted):
                missing = wanted - {floor["id"] for floor in floors}
                raise RuntimeError(
                    f"layout_floors not in layout: {sorted(missing)}")
        else:
            floors = list(layout.get("floors") or [])
        floor_collision = config.get("floor_collision") or {}
        if floor_collision.get("enabled", False):
            center = floor_collision["center_xy"]
            top_offset = float(floor_collision.get("top_offset_m", 0.0))
            model = self.models_dir / floor_collision["model"] / "model.sdf"
            for floor in floors:
                self.spawn(
                    f"floor_collision_{floor['id'].lower()}", model,
                    [float(center[0]), float(center[1]),
                     float(floor["surface_z"]) - top_offset, 0.0])
        for floor in floors:
            for table in floor.get("tables") or []:
                self.spawn(table["id"], self.models_dir / "exp6_table" / "model.sdf",
                           table["pose"])
                for cube in table.get("cubes") or []:
                    color = cube["color"]
                    self.spawn(cube["id"],
                               self.models_dir / f"exp6_cube_{color}" / "model.sdf",
                               cube["pose"])
            bin_obj = floor["bin"]
            self.spawn(bin_obj["id"],
                       self.models_dir / f"exp6_bin_{bin_obj['color']}" / "model.sdf",
                       bin_obj["pose"])

    def start_robot_state_publisher(self, robot: dict, urdf: Path) -> None:
        # Use the wildcard key: the node runs in /robotN, so the short node
        # name would not match the fully qualified name.
        params = {
            "/**": {
                "ros__parameters": {
                    "robot_description": urdf.read_text(encoding="utf-8"),
                    "frame_prefix": robot["frame_prefix"],
                    "use_sim_time": True,
                }
            }
        }
        params_file = urdf.with_suffix(".rsp.yaml")
        params_file.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")
        command = [
            "ros2", "run", "robot_state_publisher", "robot_state_publisher",
            "--ros-args",
            "-r", f"__ns:={robot['namespace']}",
            "-r", "__node:=robot_state_publisher",
            "--params-file", str(params_file),
        ]
        rsp_log = urdf.with_suffix(".rsp.log")
        with rsp_log.open("ab") as handle:
            process = subprocess.Popen(command, stdout=handle, stderr=handle)
        self.rsp_processes.append(process)
        self.get_logger().info(
            f"{robot['id']}: robot_state_publisher pid={process.pid}")

    def _spawn_overrides(self) -> dict[str, list[float]]:
        raw = str(self.get_parameter("spawn_overrides").value or "")
        overrides: dict[str, list[float]] = {}
        for item in raw.split(";"):
            item = item.strip()
            if not item:
                continue
            if ":" not in item:
                raise ValueError(f"spawn_overrides entry needs 'robot:x,y,z,yaw': {item}")
            robot_id, values = item.split(":", 1)
            parts = [float(value) for value in values.replace(",", " ").split()]
            if len(parts) != 4:
                raise ValueError(f"spawn_overrides entry needs 4 values: {item}")
            overrides[robot_id.strip()] = parts
        return overrides

    def _spawn_robots(self, robots: list[dict], config: dict, profile: str,
                      layout: dict) -> None:
        description = Path(get_package_share_directory("a1_vx300_description"))
        generator = description / "scripts" / "build_robot.py"
        overrides = self._spawn_overrides()
        locomotion_path = self.bringup_path.parent / "locomotion.yaml"
        arm_mass_scale = 1.0
        if locomotion_path.is_file():
            locomotion_cfg = yaml.safe_load(
                locomotion_path.read_text(encoding="utf-8"))
            arm_mass_scale = float(
                (locomotion_cfg.get("arm") or {}).get("mass_scale", 1.0))
        if "arm_mass_scale" in config:
            arm_mass_scale = float(config["arm_mass_scale"])
        model_dir = self.logs_dir / self.run_id / "models"
        model_dir.mkdir(parents=True, exist_ok=True)
        startup_pose = str(config.get("startup_pose", "")).strip()
        startup_path = None
        if startup_pose:
            candidate = Path(startup_pose)
            if not candidate.is_absolute():
                candidate = Path(get_package_share_directory(
                    "a1_vx300_description")) / "config" / startup_pose
            if not candidate.is_file():
                raise RuntimeError(f"startup_pose not found: {candidate}")
            startup_path = candidate
        self.startup_pose_path = startup_path
        for robot in robots:
            entity = robot["entity"]
            sdf = model_dir / f"{entity}.sdf"
            command = [
                sys.executable, str(generator),
                "--entity", entity,
                "--namespace", robot["namespace"],
                "--frame-prefix", robot["frame_prefix"],
                "--out", str(sdf),
                "--profile", str(config.get("robot_profile", profile)),
                "--arm-mass-scale", str(arm_mass_scale),
                "--leg-interface", "effort",
            ]
            if startup_path is not None:
                command += ["--startup-pose", str(startup_path)]
            if bool(config.get("attach_plugin", False)):
                command += ["--with-attach"]
            if bool(config.get("arm_collision", False)):
                command += ["--with-arm-collision"]
            if bool(config.get("arm_virtualized", False)):
                command += ["--virtualize-arm"]
            if bool(config.get("match_bare_a1", False)):
                command += ["--match-bare-a1"]
            subprocess.run(command, check=True)
            self.start_robot_state_publisher(robot, sdf.with_suffix(".urdf"))
            spawn_pose = overrides.get(robot["id"], robot["spawn"])
            if robot["id"] in overrides:
                self.get_logger().info(
                    f"{robot['id']}: spawn override {spawn_pose} "
                    f"(robots.yaml {robot['spawn']})")
            self.spawn(entity, sdf, spawn_pose, namespace=robot["namespace"])

    def run(self) -> int:
        profile = str(self.get_parameter("profile").value)
        bringup = yaml.safe_load(self.bringup_path.read_text(encoding="utf-8"))
        if profile not in bringup:
            raise RuntimeError(f"bringup config has no section: {profile}")
        config = bringup[profile]
        layout = yaml.safe_load(self.layout_path.read_text(encoding="utf-8"))
        robots = yaml.safe_load(self.robots_path.read_text(encoding="utf-8"))["robots"]
        robot_filter = {
            item.strip() for item in self.get_parameter("robot_filter").value.split(",")
            if item.strip()
        }
        if robot_filter:
            robots = [robot for robot in robots if robot["id"] in robot_filter]
            if not robots:
                raise RuntimeError(f"robot_filter selected no robots: {sorted(robot_filter)}")
        self.logger.event(
            "run.start", critical=True,
            data={"phase": "bringup", "layout": str(self.layout_path),
                  "robots": [robot["id"] for robot in robots],
                  "profile": profile},
        )
        try:
            self._pause()
            self._client(SpawnEntity, "/spawn_entity", config["service_timeout_s"])
            self._client(GetEntityState, "/gazebo/get_entity_state",
                         config["service_timeout_s"])
            self._spawn_layout(layout, config)
            self._spawn_robots(robots, config, profile, layout)
            for entity in self.entities:
                result = self.entity_state(entity)
                if not result.success:
                    raise RuntimeError(f"entity missing after spawn: {entity}")
            for robot in robots:
                self.prepare_controllers(
                    robot, list(config["controllers"]), config["controller_timeout_s"])
            # Match the verified start-up ordering: stage the folded arm and
            # closed gripper before activation/unpause.  The A1 model's SDF
            # already starts in the same pose, so this only primes the command
            # controllers; it does not hold the robot up.
            hold = config["arm_hold"]
            leg_positions = self._leg_hold_positions()
            gripper_positions = list(
                hold.get("gripper_positions", [0.030, -0.030]))
            for robot in robots:
                self.hold_all(
                    robot, leg_positions, hold["positions"],
                    gripper_positions, 0.5)
            # The controller_manager only advances inside the Gazebo update
            # loop, so activate after unpausing.  Load/configure stays paused.
            unpause = self._unpause(list(config["unpause_services"]))
            for robot in robots:
                self.activate_controllers(
                    robot, list(config["controllers"]), config["controller_timeout_s"])
            # Publish all three hold targets immediately and concurrently.
            # Sequential holds let the other controllers fall back to zero.
            for robot in robots:
                self.hold_all(
                    robot, leg_positions, hold["positions"],
                    gripper_positions, hold["duration_s"],
                    arm_ramp_s=float(hold.get("ramp_seconds", 0.0)))
            # Health gate after the arm is folded; do not insert it before the
            # first arm command or the robot can drift during bring-up.
            self.wait_clock_advance()
            time.sleep(float(config.get("settle_seconds", 0.0)))
            self.logger.event(
                "run.end", critical=True,
                data={"phase": "bringup", "ready": True,
                      "entities": len(self.entities),
                      "controllers": self.active_controllers,
                      "unpause_service": unpause},
            )
            self.get_logger().info(
                f"BRINGUP_READY run_id={self.run_id} entities={len(self.entities)} "
                f"controllers={len(self.active_controllers)}")
            return 0
        except Exception as exc:  # noqa: BLE001 - keep the process alive for logs
            self.logger.event(
                "error", level="ERROR", critical=True,
                error_code="M1_BRINGUP_FAILED", data={"message": str(exc)},
            )
            self.logger.event(
                "run.end", critical=True,
                data={"phase": "bringup", "ready": False, "error": str(exc)},
            )
            self.get_logger().error(f"M1_FAILED run_id={self.run_id}: {exc}")
            traceback.print_exc()
            return 1


def main(args=None) -> int:
    rclpy.init(args=args)
    node = M1Bringup()
    try:
        return node.run()
    finally:
        node.logger.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
