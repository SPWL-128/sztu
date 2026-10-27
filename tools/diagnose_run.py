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
            left_pos = next(
                (pos for token, pos in present if token.startswith(left)),
                None)
            right_pos = next(
                (pos for token, pos in present if token.startswith(right)),
                None)
            if left_pos is not None and right_pos is not None and right_pos < left_pos:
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
    parser.add_argument("--task", default="")
    args = parser.parse_args()

    run_dir = Path(args.run)
    if not run_dir.is_dir():
        print(f"RESULT: UNKNOWN\nSUMMARY: missing run directory {run_dir}")
        return 2
    events, schema_errors, dropped = _load_events(run_dir)
    if args.robot:
        events = [item for item in events
                  if item.robot_id in (args.robot, "fleet")]
    if args.task:
        events = [item for item in events if item.task_id in (args.task, "")]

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

    unknown_events = sorted({
        item.event for item in events
        if item.event not in {
            "run.start", "run.end", "nav.requested", "nav.goal_sent",
            "nav.result", "nav.resume", "localization.status",
            "locomotion.ready", "locomotion.status", "locomotion.command",
            "locomotion.result", "log.dropped", "log.flush", "error",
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
        elif "M1_BRINGUP" in code:
            suggested = "检查 bring-up 服务、控制器与 Gazebo 日志"
        else:
            suggested = "检查第一个异常事件前后的日志与真值"
    elif missing or violations:
        suggested = "检查事件发射点与 config/event_contracts.yaml 契约"

    task_id = args.task
    if not task_id:
        task_id = next(
            (item.task_id for item in events
             if item.task_id and item.event.startswith("nav.")), "")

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
