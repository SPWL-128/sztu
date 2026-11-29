#!/usr/bin/env python3
"""Diagnose one exp6 run against config/event_contracts.yaml.

Diagnosis is for locating the first anomaly only.  It is not a PASS/FAIL
criterion for navigation; that remains truth/entity-state acceptance.
"""

from __future__ import annotations

import argparse
import datetime
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
REQUIRED_FIELDS = (
    "schema_version", "event_id", "run_id", "robot_id", "node",
    "event", "level", "source", "sim_time")


@dataclass
class Event:
    raw: dict
    sim_time: float
    event: str
    robot_id: str
    task_id: str
    error_code: str
    state_to: str
    node: str
    node_seq: int

    @property
    def data(self) -> dict:
        return self.raw.get("data") or {}


def _load_events(run_dir: Path) -> tuple[list[Event], list[str], int]:
    events: list[Event] = []
    schema_errors: list[str] = []
    dropped = 0
    for path in sorted(run_dir.rglob("*.jsonl")):
        try:
            lines = path.read_text(encoding="utf-8").splitlines()
        except OSError as exc:
            schema_errors.append(f"{path}: {exc}")
            continue
        for lineno, line in enumerate(lines, 1):
            if not line.strip():
                continue
            try:
                raw = json.loads(line)
            except json.JSONDecodeError as exc:
                schema_errors.append(f"{path}:{lineno}: bad JSON: {exc}")
                continue
            missing = [field for field in REQUIRED_FIELDS if field not in raw]
            if missing or raw.get("schema_version") != 2:
                schema_errors.append(
                    f"{path}:{lineno}: missing={missing} "
                    f"schema={raw.get('schema_version')}")
                continue
            event = Event(
                raw=raw,
                sim_time=float(raw.get("sim_time") or 0.0),
                event=str(raw.get("event") or ""),
                robot_id=str(raw.get("robot_id") or ""),
                task_id=str(raw.get("task_id") or ""),
                error_code=str(raw.get("error_code") or ""),
                state_to=str(raw.get("state_to") or ""),
                node=str(raw.get("node") or ""),
                node_seq=int(raw.get("node_seq") or 0),
            )
            events.append(event)
            if event.event in ("log.dropped", "log.flush"):
                value = event.data.get("dropped_total",
                                       event.data.get("dropped", 0))
                try:
                    dropped = max(dropped, int(value))
                except (TypeError, ValueError):
                    pass
    events.sort(key=lambda item: (item.sim_time, item.node_seq))
    return events, schema_errors, dropped


def _first(events: list[Event], name: str) -> Event | None:
    return next((item for item in events if item.event == name), None)


def _contract_applies(name: str, events: list[Event]) -> bool:
    first_event = {
        "bringup": "run.start",
        "navigate": "nav.requested",
        "locomotion": "locomotion.command",
        "pick_place": "task.assigned",
        "cross_floor": "stair.approach",
        "grasp": "grasp.ik",
        "place": "grasp.detach",
        "fleet": "task.assigned",
    }.get(name)
    return bool(first_event) and _first(events, first_event) is not None


def _event_matches(event: Event, token: str) -> bool:
    if ":" not in token:
        return event.event == token
    name, value = token.split(":", 1)
    if event.event != name:
        return False
    return (event.state_to == value or
            str(event.data.get("state", "")) == value)


def _sequence_positions(
        events: list[Event], sequence: list[str]) -> list[int | None]:
    positions: list[int | None] = []
    cursor = 0
    for token in sequence:
        found = None
        for idx in range(cursor, len(events)):
            if _event_matches(events[idx], token):
                found = idx
                break
        positions.append(found)
        if found is not None:
            cursor = found + 1
    return positions


def _add_anomaly(
        anomalies: list[dict], event: Event, reason: str,
        error_code: str = "", suggested: str = "") -> None:
    anomalies.append({
        "sim_time": event.sim_time,
        "event": event.event,
        "reason": reason,
        "error_code": error_code or event.error_code,
        "caused_by": event.raw.get("caused_by", ""),
        "suggested_check": suggested,
    })


def _check_navigate(
        events: list[Event], contract: dict,
        anomalies: list[dict], missing: list[str],
        violations: list[str], notes: list[dict]) -> None:
    timeout = float((contract.get("timeouts_s") or {}).get("nav.result", 180.0))
    nav_events = [item for item in events if item.event.startswith("nav.")
                  or item.event in ("localization.status", "error")]
    task_ids = sorted({item.task_id for item in nav_events if item.task_id})
    if not task_ids:
        task_ids = [""]
    for task_id in task_ids:
        group = [item for item in nav_events if item.task_id == task_id]
        requested = next(
            (item for item in group if item.event == "nav.requested"), None)
        if requested is None:
            continue
        goal = next(
            (item for item in group if item.event == "nav.goal_sent"), None)
        result = next(
            (item for item in group if item.event == "nav.result"), None)
        if goal is None:
            missing.append(f"nav.goal_sent[{task_id}]")
        elif goal.sim_time < requested.sim_time:
            violations.append(
                f"nav.goal_sent before nav.requested ({task_id})")
        if result is None:
            missing.append(f"nav.result[{task_id}]")
        else:
            if goal is not None and result.sim_time < goal.sim_time:
                violations.append(
                    f"nav.result before nav.goal_sent ({task_id})")
            if goal is not None and result.sim_time - goal.sim_time > timeout:
                _add_anomaly(
                    anomalies, result,
                    f"nav.result took {result.sim_time - goal.sim_time:.1f}s "
                    f"> {timeout:.1f}s", "NAV_TIMEOUT",
                    "检查 nav3d planned_goal/partial、目标校验与定位")
            if not bool(result.data.get("success", True)):
                code = result.error_code or "NAV_FAILED"
                _add_anomaly(
                    anomalies, result,
                    f"nav.result success=false error={code}", code,
                    "检查该目标前后的 localization.status、nav3d status 与真值")
    for item in events:
        if item.event == "error":
            _add_anomaly(
                anomalies, item, "error event",
                item.error_code or "UNKNOWN",
                "检查 error 事件的上下文与对应节点")
        elif item.event == "nav.result" and item.error_code:
            _add_anomaly(
                anomalies, item,
                f"nav.result error={item.error_code}", item.error_code,
                "检查该目标前后的 localization.status、nav3d status 与真值")
        elif item.event == "localization.status":
            state = str(item.data.get("state", ""))
            if state in ("lost", "lost_for_navigation", "jump"):
                notes.append({
                    "sim_time": item.sim_time,
                    "event": item.event,
                    "state": state,
                    "reason": item.data.get("reason", ""),
                })


def _check_locomotion(
        events: list[Event], contract: dict,
        anomalies: list[dict], missing: list[str],
        violations: list[str]) -> None:
    timeout = float(
        (contract.get("timeouts_s") or {}).get("locomotion.result", 120.0))
    ready = next(
        (item for item in events if item.event == "locomotion.ready"), None)
    commands = [item for item in events if item.event == "locomotion.command"]
    results = [item for item in events if item.event == "locomotion.result"]
    if ready is None:
        missing.append("locomotion.ready")
    for command in commands:
        if ready is not None and command.sim_time < ready.sim_time:
            violations.append("locomotion.command before locomotion.ready")
        result = next(
            (item for item in results if item.sim_time >= command.sim_time),
            None)
        if result is None:
            missing.append(
                f"locomotion.result after command at {command.sim_time:.2f}")
            continue
        if result.sim_time - command.sim_time > timeout:
            _add_anomaly(
                anomalies, result,
                f"locomotion.result took "
                f"{result.sim_time - command.sim_time:.1f}s "
                f"> {timeout:.1f}s", "LOCO_TIMEOUT",
                "检查 CHAMP 进程与 locomotion/status")
        if result.error_code:
            _add_anomaly(
                anomalies, result,
                f"locomotion.result error={result.error_code}",
                result.error_code, "检查 CHAMP 状态与足端接触")
    for item in events:
        if item.event == "locomotion.status" and (
                item.state_to == "FAULT" or
                str(item.data.get("state", "")) == "FAULT"):
            _add_anomaly(
                anomalies, item, "locomotion FAULT", "LOCO_FAULT",
                "检查 CHAMP 进程、locomotion/status、足端接触")


def _check_bringup(
        events: list[Event], contract: dict,
        anomalies: list[dict], missing: list[str],
        violations: list[str]) -> None:
    timeout = float((contract.get("timeouts_s") or {}).get("run.end", 180.0))
    start = _first(events, "run.start")
    end = _first(events, "run.end")
    if start is None:
        missing.append("run.start")
    if end is None:
        missing.append("run.end")
    if start is not None and end is not None:
        if end.sim_time < start.sim_time:
            violations.append("run.end before run.start")
        if end.sim_time - start.sim_time > timeout:
            _add_anomaly(
                anomalies, end,
                f"run.end took {end.sim_time - start.sim_time:.1f}s "
                f"> {timeout:.1f}s", "M1_BRINGUP_TIMEOUT",
                "检查 bring-up 服务/控制器")
        if end.data.get("ready") is False:
            _add_anomaly(
                anomalies, end, "run.end ready=false",
                end.error_code or "M1_BRINGUP_FAILED",
                "检查 run.end 的 error 与 m1_bringup 日志")


def _check_generic(
        events: list[Event], contract: dict, name: str,
        missing: list[str], violations: list[str]) -> None:
    sequence = list(contract.get("required_sequence") or [])
    positions = _sequence_positions(events, sequence)
    for token, pos in zip(sequence, positions):
        if pos is None:
            missing.append(token)
    present = [(token, pos) for token, pos in zip(sequence, positions)
               if pos is not None]
    for index, (token, pos) in enumerate(present):
        for later_token, later_pos in present[index + 1:]:
            if later_pos < pos:
                violations.append(f"{later_token} before {token}")
    for invariant in contract.get("invariants") or []:
        text = str(invariant)
        if " before " in text:
            left, right = text.split(" before ", 1)
            left_positions = [pos for token, pos in present
                              if token.startswith(left)]
            right_positions = [pos for token, pos in present
                               if token.startswith(right)]
            if left_positions and right_positions:
                if not any(right_pos > left_pos
                           for left_pos in left_positions
                           for right_pos in right_positions):
                    violations.append(text)
    if not contract.get("required_sequence"):
        missing.append(f"{name}: empty contract")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True)
    parser.add_argument("--contracts", default="config/event_contracts.yaml")
    parser.add_argument("--out", default="")
    parser.add_argument("--baseline", default="")
    parser.add_argument("--robot", default="")
    parser.add_argument("--task", default="",
                        help="contract name, e.g. pick_place")
    parser.add_argument("--task-id", default="",
                        help="optional event task_id filter")
    args = parser.parse_args()

    run_dir = Path(args.run)
    if not run_dir.is_dir():
        print(f"RESULT: UNKNOWN\nSUMMARY: missing run directory {run_dir}")
        return 2
    events, schema_errors, dropped = _load_events(run_dir)
    if args.robot:
        events = [item for item in events
                  if item.robot_id in (args.robot, "fleet")]
    if args.task_id:
        events = [item for item in events
                  if item.task_id in (args.task_id, "")]

    contracts = yaml.safe_load(
        Path(args.contracts).read_text(encoding="utf-8"))
    task_contracts = contracts.get("tasks") or {}
    fleet_contract = contracts.get("fleet") or {}
    anomalies: list[dict] = []
    missing: list[str] = []
    violations: list[str] = []
    notes: list[dict] = []
    evaluated: list[str] = []
    skipped: list[str] = []

    if not events:
        schema_errors.append("no schema-v2 events found")

    selected = [args.task] if args.task else list(task_contracts.keys())
    for name in selected:
        contract = task_contracts.get(name)
        if contract is None:
            schema_errors.append(f"contract not found: {name}")
            continue
        if not args.task and not _contract_applies(name, events):
            skipped.append(name)
            continue
        evaluated.append(name)
        if name == "navigate":
            _check_navigate(events, contract, anomalies, missing,
                            violations, notes)
        elif name == "locomotion":
            _check_locomotion(events, contract, anomalies, missing,
                              violations)
        elif name == "bringup":
            _check_bringup(events, contract, anomalies, missing, violations)
        else:
            _check_generic(events, contract, name, missing, violations)
    if args.task == "fleet" or (not args.task and _contract_applies(
            "fleet", events)):
        evaluated.append("fleet")
        _check_generic(events, fleet_contract, "fleet", missing, violations)

    for item in events:
        if item.event == "place.verified":
            data = item.data
            if data.get("truth") == "UNKNOWN":
                _add_anomaly(
                    anomalies, item,
                    "place.verified truth=UNKNOWN",
                    "PLACE_VERIFY_UNKNOWN",
                    "检查 /gazebo/get_entity_state、方块/筐模型名")
            elif data.get("inside_bin") is False:
                _add_anomaly(
                    anomalies, item,
                    "place.verified inside_bin=false",
                    "PLACE_OUTSIDE_BIN",
                    "检查放置点、精对准和真值局部坐标")
        elif (item.event == "task.result"
              and item.data.get("success") is False):
            _add_anomaly(
                anomalies, item, "task.result success=false",
                item.error_code or "TASK_FAILED",
                "检查 task.result 前的最后一个技能与验收事件")
        elif item.event in ("arm.base_hold_timeout", "arm.base_moved"):
            _add_anomaly(
                anomalies, item, f"{item.event}",
                item.error_code or "BASE_NOT_STILL",
                "检查 unitree_guide/base_hold、fixed stand 与 arm/motion_request 心跳")

    unknown_events = sorted({
        item.event for item in events
        if item.event not in {
            "run.start", "run.end", "nav.requested", "nav.goal_sent",
            "nav.result", "nav.resume", "localization.status",
            "locomotion.ready", "locomotion.status", "locomotion.command",
            "locomotion.result", "log.dropped", "log.flush", "error",
            "task.assigned", "task.result", "mission.timeout",
            "mission.canceled", "bt.node_enter", "bt.node_exit", "bt.retry",
            "bt.fallback", "skill.started", "skill.result", "skill.failed",
            "perception.detections", "perception.prior_mismatch",
            "stance.planned", "stance.pre_pose", "mission.fine_align",
            "stance.pre_pose_fallback",
            "mission.turn_start", "mission.turn_done", "grasp.revalidate",
            "grasp.revalidate_failed", "retreat.start", "retreat.done",
            "grasp.ik", "grasp.attach", "grasp.lift", "grasp.detach",
            "place.verified", "perception.status", "perception.lost",
            "grasp.started", "grasp.succeeded", "grasp.failed",
            "grasp.state", "grasp.align", "DETECTION_FAILED",
            "DETECTION_READY", "POSE_6D",
            "arm.motion_start", "arm.motion_end",
            "arm.base_hold_timeout", "arm.base_moved",
            "stair.approach", "stair.stow", "stair.policy_switch",
            "stair.policy_restore", "stair.traverse_start",
            "stair.traverse_end",
            "floor.switch_start", "floor.switch_end", "floor.ready",
        }
    })

    result = "PASS"
    if dropped > 0 or schema_errors:
        result = "UNKNOWN"
    elif anomalies or missing or violations:
        result = "FAIL"

    first = None
    if anomalies:
        first = min(anomalies, key=lambda item: item["sim_time"])
        if result == "FAIL":
            first = dict(first)
            first.pop("suggested_check", None)
    suggested = ""
    if first is not None:
        code = first.get("error_code", "")
        if code == "LOCALIZATION_LOST":
            suggested = ("检查 localization/status、open3d ICP fitness、"
                         "地图与初始位姿")
        elif code in ("LOCO_FAULT", "LOCO_NOT_READY"):
            suggested = "检查 CHAMP 进程、locomotion/status、足端接触与 IMU"
        elif code == "NAV_TIMEOUT":
            suggested = "检查 nav3d planned_goal/partial、目标校验与定位"
        elif code == "MISSION_TIMEOUT":
            suggested = "检查 bt.tick_period_ms、技能超时和总 timeout_s"
        elif code in ("SKILL_TIMEOUT", "SKILL_UNAVAILABLE", "SKILL_BUSY",
                      "SKILL_REJECTED"):
            suggested = "检查 skill_server、SkillCommand 事件和技能超时"
        elif code == "BT_INTERNAL_ERROR":
            suggested = "检查 BT XML 端口、SkillCommand result_json 与日志"
        elif "M1_BRINGUP" in code:
            suggested = "检查 bring-up 服务、控制器与 Gazebo 日志"
        else:
            suggested = "检查第一个异常事件前后的日志与真值"
    elif missing or violations:
        suggested = "检查事件发射点与 config/event_contracts.yaml 契约"

    task_id = args.task_id
    if not task_id:
        task_id = next(
            (item.task_id for item in events
             if item.task_id and item.event.startswith("nav.")), "")

    bt_nodes = [item.state_to for item in events
                if item.event == "bt.node_enter" and item.state_to]
    bt_retries = [
        {
            "node": item.state_to,
            "attempt": item.data.get("attempt"),
            "max_retries": item.data.get("max_retries"),
            "error_code": item.error_code,
        }
        for item in events if item.event == "bt.retry"
    ]
    bt_fallbacks = [
        {
            "node": item.state_to,
            "error_code": item.error_code,
        }
        for item in events if item.event == "bt.fallback"
    ]
    diagnosis = {
        "run_id": run_dir.name,
        "task_id": task_id,
        "result": result,
        "first_anomaly": first,
        "missing_events": sorted(set(missing)),
        "invariant_violations": sorted(set(violations)),
        "dropped_events": dropped,
        "suggested_check": suggested,
        "notes": notes,
        "bt_nodes": bt_nodes,
        "bt_retries": bt_retries,
        "bt_fallbacks": bt_fallbacks,
        "bt_retry_count": len(bt_retries),
        "bt_fallback_count": len(bt_fallbacks),
        "contracts_evaluated": evaluated,
        "contracts_skipped": skipped,
        "unknown_events": unknown_events,
        "schema_errors": schema_errors,
        "event_count": len(events),
        "generated_at": datetime.datetime.now().astimezone().isoformat(
            timespec="seconds"),
    }
    if args.baseline and Path(args.baseline).is_file():
        baseline = json.loads(Path(args.baseline).read_text(encoding="utf-8"))
        diagnosis["baseline_diff"] = {
            "baseline_result": baseline.get("result"),
            "baseline_first_event": (
                (baseline.get("first_anomaly") or {}).get("event")),
            "current_first_event": (
                (first or {}).get("event")),
        }
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps(diagnosis, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    print(f"RESULT: {result}")
    if first:
        print(f"FIRST_ANOMALY: t={first['sim_time']:.2f} "
              f"event={first['event']} code={first.get('error_code', '')} "
              f"reason={first.get('reason', '')}")
    if missing:
        print(f"MISSING_EVENTS: {', '.join(sorted(set(missing)))}")
    if violations:
        print(f"INVARIANTS: {', '.join(sorted(set(violations)))}")
    print(f"DROPPED_EVENTS: {dropped}")
    print(f"SUMMARY: {result} events={len(events)} "
          f"evaluated={evaluated} skipped={skipped}")
    if result == "UNKNOWN":
        return 2
    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
