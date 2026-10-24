"""Minimal schema-v2 JSONL event writer for M1 bring-up.

The full async writer, ring buffer, replay and diagnosis tools land in M2.
M1 only needs run.start / run.end / error and a stable field contract.
"""

from __future__ import annotations

import json
import os
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SCHEMA_VERSION = 2
MAX_EVENT_BYTES = 4096


def make_run_id() -> str:
    return datetime.now().strftime("%Y%m%d-%H%M%S")


class EventLogger:
    def __init__(
        self,
        run_id: str,
        robot_id: str,
        node: str,
        clock=None,
        logs_dir: str | Path | None = None,
        test_id: str = "",
        case: str = "",
        seed: int | None = None,
        source: str = "system",
    ) -> None:
        self.run_id = run_id
        self.robot_id = robot_id
        self.node = node
        self.clock = clock
        self.test_id = test_id
        self.case = case
        self.seed = seed
        self.source = source
        base = Path(logs_dir or os.environ.get("EXP6_LOGS", "logs"))
        subdir = "fleet" if robot_id == "fleet" else robot_id
        self.path = base / run_id / subdir / f"{node}.jsonl"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.node_seq = 0

    def _sim_time(self) -> float:
        if self.clock is None:
            return 0.0
        try:
            return float(self.clock.now().nanoseconds) / 1e9
        except Exception:
            return 0.0

    def event(
        self,
        event: str,
        level: str = "INFO",
        critical: bool = False,
        caused_by: str = "",
        task_id: str = "",
        entity_id: str = "",
        error_code: str = "",
        state_from: str = "",
        state_to: str = "",
        data: dict[str, Any] | None = None,
    ) -> str:
        self.node_seq += 1
        event_id = f"{self.run_id}-{self.node}-{self.node_seq:04d}"
        record: dict[str, Any] = {
            "schema_version": SCHEMA_VERSION,
            "event_id": event_id,
            "node_seq": self.node_seq,
            "run_id": self.run_id,
            "sim_time": self._sim_time(),
            "wall_time": datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds"),
            "robot_id": self.robot_id,
            "node": self.node,
            "task_id": task_id,
            "event": event,
            "level": level,
            "critical": critical,
            "source": self.source,
        }
        if caused_by:
            record["caused_by"] = caused_by
        if self.test_id:
            record["test_id"] = self.test_id
        if self.case:
            record["case"] = self.case
        if self.seed is not None:
            record["seed"] = int(self.seed)
        if entity_id:
            record["entity_id"] = entity_id
        if error_code:
            record["error_code"] = error_code
        if state_from:
            record["state_from"] = state_from
        if state_to:
            record["state_to"] = state_to
        if data:
            record["data"] = data

        payload = json.dumps(record, ensure_ascii=False)
        if len(payload.encode("utf-8")) > MAX_EVENT_BYTES:
            record["data"] = {
                "truncated": True,
                "keys": sorted(record.get("data", {}).keys()),
            }
            payload = json.dumps(record, ensure_ascii=False)
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(payload + "\n")
            if critical:
                stream.flush()
                os.fsync(stream.fileno())
        return event_id
