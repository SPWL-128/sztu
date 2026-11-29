#!/usr/bin/env python3
"""Replay exp6 JSONL events as a timeline and summary.

Parsing success is not task success; PASS/FAIL still comes from truth/entity
state in summary.json.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

KNOWN_EVENTS = {
    "run.start", "run.end", "task.assigned", "task.reassigned", "task.result",
    "mission.state", "nav.requested", "nav.goal_sent", "nav.result",
    "nav.resume", "nav.progress", "perception.detections", "perception.lost",
    "stance.candidates", "stance.planned", "stance.rejected", "grasp.ik",
    "grasp.attach", "grasp.detach", "grasp.lift", "place.verified",
    "localization.status", "locomotion.ready", "locomotion.status",
    "locomotion.command", "locomotion.result", "locomotion.fault",
    "resource.request", "resource.grant", "resource.release",
    "resource.timeout", "traffic.token_grant", "traffic.wait",
    "safety.estop", "log.dropped", "log.flush", "error",
}


def _load(path: Path) -> tuple[list[dict], list[str], int]:
    rows: list[dict] = []
    errors: list[str] = []
    dropped = 0
    for file in sorted(path.rglob("*.jsonl")):
        for lineno, line in enumerate(
                file.read_text(encoding="utf-8").splitlines(), 1):
            if not line.strip():
                continue
            try:
                raw = json.loads(line)
            except json.JSONDecodeError as exc:
                errors.append(f"{file}:{lineno}: {exc}")
                continue
            if raw.get("schema_version") != 2:
                errors.append(f"{file}:{lineno}: schema_version != 2")
                continue
            raw["_file"] = str(file)
            raw["_line"] = lineno
            rows.append(raw)
            if raw.get("event") in ("log.dropped", "log.flush"):
                data = raw.get("data") or {}
                value = data.get("dropped_total", data.get("dropped", 0))
                try:
                    dropped = max(dropped, int(value))
                except (TypeError, ValueError):
                    pass
    rows.sort(key=lambda item: (
        float(item.get("sim_time") or 0.0), int(item.get("node_seq") or 0)))
    return rows, errors, dropped


def _state_durations(rows: list[dict]) -> dict:
    durations: dict[str, float] = {}
    states = [(float(row.get("sim_time") or 0.0),
               str(row.get("state_to") or row.get("data", {}).get("state", "")))
              for row in rows if row.get("event") == "mission.state"]
    for (start, state), (end, _next) in zip(states, states[1:]):
        durations[state] = durations.get(state, 0.0) + max(0.0, end - start)
    return durations


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True)
    parser.add_argument("--robot", default="")
    parser.add_argument("--task", default="")
    parser.add_argument("--out-json", default="")
    parser.add_argument("--out-csv", default="")
    args = parser.parse_args()

    run_dir = Path(args.run)
    if not run_dir.is_dir():
        print(f"RESULT: FAIL\nSUMMARY: missing run directory {run_dir}")
        return 2
    rows, errors, dropped = _load(run_dir)
    if args.robot:
        rows = [row for row in rows
                if row.get("robot_id") in (args.robot, "fleet")]
    if args.task:
        rows = [row for row in rows if row.get("task_id") in (args.task, "")]
    if not rows:
        print(f"RESULT: FAIL\nSUMMARY: no schema-v2 events in {run_dir}")
        return 2

    timeline = []
    for row in rows:
        timeline.append({
            "sim_time": row.get("sim_time"),
            "wall_time": row.get("wall_time", ""),
            "robot_id": row.get("robot_id", ""),
            "node": row.get("node", ""),
            "task_id": row.get("task_id", ""),
            "event": row.get("event", ""),
            "level": row.get("level", ""),
            "critical": row.get("critical", False),
            "error_code": row.get("error_code", ""),
            "state_from": row.get("state_from", ""),
            "state_to": row.get("state_to", ""),
            "entity_id": row.get("entity_id", ""),
            "data": json.dumps(row.get("data") or {}, ensure_ascii=False,
                               separators=(",", ":")),
        })
    event_counts = Counter(item["event"] for item in timeline)
    unknown = sorted(set(event_counts) - KNOWN_EVENTS)
    errors_by_code = Counter(
        item["error_code"] for item in timeline if item["error_code"])
    summary = {
        "schema_version": 1,
        "run_id": run_dir.name,
        "event_count": len(timeline),
        "first_sim_time": timeline[0]["sim_time"],
        "last_sim_time": timeline[-1]["sim_time"],
        "by_event": dict(sorted(event_counts.items())),
        "by_robot": dict(sorted(Counter(
            item["robot_id"] for item in timeline).items())),
        "by_level": dict(sorted(Counter(
            item["level"] for item in timeline).items())),
        "unknown_events": unknown,
        "dropped_events": dropped,
        "errors_by_code": dict(sorted(errors_by_code.items())),
        "mission_state_durations_s": _state_durations(rows),
        "task_ids": sorted({item["task_id"] for item in timeline
                            if item["task_id"]}),
        "parse_errors": errors,
        "note": "timeline replay only; not an acceptance verdict",
    }

    if args.out_json:
        out = Path(args.out_json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
    if args.out_csv:
        out = Path(args.out_csv)
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(timeline[0]))
            writer.writeheader()
            writer.writerows(timeline)

    print(f"RESULT: PASS (parse only)")
    print(f"SUMMARY: events={len(timeline)} unknown={unknown} "
          f"dropped={dropped} errors={len(errors)}")
    if errors:
        for error in errors[:10]:
            print(f"  PARSE {error}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
