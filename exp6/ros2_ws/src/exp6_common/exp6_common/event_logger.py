"""Schema-v2 JSONL event writer with an optional async queue.

Early nodes used the synchronous path.  Async nodes enable ``async_write`` so control
callbacks never block on disk I/O; critical events are still flushed before the
caller continues, and a bounded queue records ``log.dropped`` instead of
silently losing events.
"""

from __future__ import annotations

import atexit
import json
import os
import queue
import threading
from collections import deque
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
        async_write: bool = False,
        ring_buffer_events: int = 2000,
        queue_size: int = 10000,
        flush_on_critical: bool = True,
        config_hash: str = "",
        git_commit: str = "",
    ) -> None:
        self.run_id = run_id
        self.robot_id = robot_id
        self.node = node
        self.clock = clock
        self.test_id = test_id
        self.case = case
        self.seed = seed
        self.source = source
        self.config_hash = config_hash
        self.git_commit = git_commit
        self.async_write = bool(async_write)
        self.flush_on_critical = bool(flush_on_critical)
        base = Path(logs_dir or os.environ.get("EXP6_LOGS", "logs"))
        subdir = "fleet" if robot_id == "fleet" else robot_id
        self.path = base / run_id / subdir / f"{node}.jsonl"
        self.crash_path = self.path.with_name("crash.jsonl")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.node_seq = 0
        self.dropped = 0
        self._closed = False
        self._clean_close = False
        self._ring = deque(maxlen=max(1, int(ring_buffer_events)))
        self._write_lock = threading.Lock()
        self._queue: queue.Queue | None = None
        self._writer: threading.Thread | None = None
        if self.async_write:
            self._queue = queue.Queue(maxsize=max(1, int(queue_size)))
            self._writer = threading.Thread(
                target=self._writer_loop, name=f"{node}-event-writer", daemon=True)
            self._writer.start()
        atexit.register(self._atexit)

    def _sim_time(self) -> float:
        if self.clock is None:
            return 0.0
        try:
            return float(self.clock.now().nanoseconds) / 1e9
        except Exception:
            return 0.0

    def _build_record(
        self,
        event: str,
        level: str,
        critical: bool,
        caused_by: str,
        task_id: str,
        entity_id: str,
        error_code: str,
        state_from: str,
        state_to: str,
        data: dict[str, Any] | None,
    ) -> dict[str, Any]:
        self.node_seq += 1
        event_id = f"{self.run_id}-{self.node}-{self.node_seq:04d}"
        record: dict[str, Any] = {
            "schema_version": SCHEMA_VERSION,
            "event_id": event_id,
            "node_seq": self.node_seq,
            "run_id": self.run_id,
            "sim_time": self._sim_time(),
            "wall_time": datetime.now(timezone.utc).astimezone().isoformat(
                timespec="milliseconds"),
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
        if self.config_hash:
            record["config_hash"] = self.config_hash
        if self.git_commit:
            record["git_commit"] = self.git_commit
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
        self._last_event_id = event_id
        return record

    def _encode(self, record: dict[str, Any]) -> str:
        payload = json.dumps(record, ensure_ascii=False)
        if len(payload.encode("utf-8")) > MAX_EVENT_BYTES:
            record["data"] = {
                "truncated": True,
                "keys": sorted(record.get("data", {}).keys()),
            }
            payload = json.dumps(record, ensure_ascii=False)
        return payload

    def _write_payload(self, payload: str, flush: bool = False) -> None:
        with self._write_lock:
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(payload + "\n")
                if flush:
                    stream.flush()
                    os.fsync(stream.fileno())

    def _writer_loop(self) -> None:
        assert self._queue is not None
        while True:
            item = self._queue.get()
            if item is None:
                self._queue.task_done()
                return
            payload, flush, done = item
            try:
                self._write_payload(payload, flush=flush)
            finally:
                if done is not None:
                    done.set()
                self._queue.task_done()

    def _record_drop(self) -> None:
        self.dropped += 1
        record = self._build_record(
            "log.dropped", "WARN", False, "", "", "", "", "", "",
            {"dropped_total": self.dropped, "reason": "queue_full"})
        try:
            self._write_payload(self._encode(record))
        except Exception:
            pass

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
        record = self._build_record(
            event, level, critical, caused_by, task_id, entity_id,
            error_code, state_from, state_to, data)
        event_id = record["event_id"]
        payload = self._encode(record)
        if self._closed:
            return event_id
        self._ring.append(payload)

        if not self.async_write:
            self._write_payload(payload, flush=critical and self.flush_on_critical)
            return event_id

        assert self._queue is not None
        needs_flush = bool(critical and self.flush_on_critical)
        done = threading.Event() if needs_flush else None
        try:
            self._queue.put_nowait((payload, needs_flush, done))
        except queue.Full:
            self._record_drop()
            if needs_flush:
                self._write_payload(payload, flush=True)
            return event_id
        if done is not None and not done.wait(timeout=2.0):
            self._write_payload(payload, flush=True)
        return event_id

    def flush(self) -> None:
        if self.async_write and self._queue is not None:
            self._queue.join()
        if not self._closed:
            self.event("log.flush", level="DEBUG", critical=False,
                       data={"dropped": self.dropped})
            if self.async_write and self._queue is not None:
                self._queue.join()

    def close(self) -> None:
        if self._closed:
            return
        self.event("log.flush", level="INFO", critical=True,
                   data={"dropped": self.dropped})
        if self.async_write and self._queue is not None:
            self._queue.join()
            self._queue.put(None)
            if self._writer is not None:
                self._writer.join(timeout=5.0)
        self._closed = True
        self._clean_close = True
        self._ring.clear()

    def _atexit(self) -> None:
        if self._clean_close or not self._ring:
            return
        try:
            with self.crash_path.open("a", encoding="utf-8") as stream:
                for payload in self._ring:
                    stream.write(payload + "\n")
        except Exception:
            pass
