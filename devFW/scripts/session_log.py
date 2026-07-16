"""PC-side lossless session recorder.

Records every decoded RX event and every TX command as one JSON line each, so
an entire run - positions, enable/disable state, calibration events, drops,
timing - can be reconstructed later without touching hardware again. Mirrors
backend.py's queue + background-thread pattern: record() only enqueues, so
recording can never block the serial RX thread or the UI.

Decoded JSONL only, no raw-byte capture - human-greppable, and directly
replayable by feeding recorded events back through the same fake-backend
pattern mock_ui_smoke_test.py already demonstrates.
"""
from __future__ import annotations

import json
import logging
import queue
import threading
import time
from pathlib import Path
from typing import Any

log = logging.getLogger(__name__)

LOG_DIR = Path(__file__).resolve().parent / "logs"


def _json_default(obj: Any) -> Any:
    if isinstance(obj, (bytes, bytearray, memoryview)):
        return bytes(obj).hex()
    return str(obj)


class SessionRecorder:
    def __init__(self, log_dir: Path | str = LOG_DIR) -> None:
        self.log_dir = Path(log_dir)
        self.path: Path | None = None
        self._q: queue.Queue[dict | None] = queue.Queue()
        self._thread: threading.Thread | None = None
        self._file = None

    @property
    def is_recording(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> Path:
        if self.is_recording:
            return self.path  # type: ignore[return-value]

        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.path = self.log_dir / f"session_{time.strftime('%Y%m%dT%H%M%S')}.jsonl"
        self._file = open(self.path, "a", encoding="utf-8")
        self._q = queue.Queue()
        self._thread = threading.Thread(target=self._writer, daemon=True, name="session-recorder")
        self._thread.start()
        log.info("session recording started: %s", self.path)
        return self.path

    def stop(self) -> None:
        if not self.is_recording:
            return

        self._q.put(None)
        assert self._thread is not None
        self._thread.join(timeout=2.0)

        if self._thread.is_alive():
            log.warning("session recorder thread did not stop cleanly")

        self._thread = None

        if self._file is not None:
            self._file.close()
            self._file = None

        log.info("session recording stopped")

    def record(self, kind: str, data: dict) -> None:
        if not self.is_recording:
            return

        self._q.put({"kind": kind, "recorded_ns": time.time_ns(), "data": data})

    def _writer(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                break

            try:
                line = json.dumps(item, default=_json_default)
            except (TypeError, ValueError) as exc:
                log.error("session recorder: failed to serialize event: %s", exc)
                continue

            try:
                self._file.write(line + "\n")
                self._file.flush()
            except OSError as exc:
                log.error("session recorder: write failed: %s", exc)
