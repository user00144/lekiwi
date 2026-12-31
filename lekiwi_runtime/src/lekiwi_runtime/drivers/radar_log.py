"""Append every radar frame, uncapped and unmerged, to a local JSONL file for later mapping."""

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import sys
import threading
import time

MIN_FREE_BYTES = 1024 ** 3
FREE_CHECK_LINES = 200


class RadarLog:
    """One file per runtime start, created with the first radar frame.

    A disk problem stops the recording with a message; it never reaches sensing or motion."""

    def __init__(self, directory, meta: dict | None = None):
        self.directory, self.meta = Path(directory), dict(meta or {})
        self.path: Path | None = None
        self.error: str | None = None
        self._file = None
        self._lines = 0
        self._closed = False
        self._lock = threading.Lock()

    def frame(self, sample: dict, imu: dict | None = None) -> None:
        self._write("radar", {**sample, "imu": imu}, create=True)

    def event(self, kind: str, data: dict) -> None:
        """Motion commands; ignored until a radar frame has opened the file."""
        self._write(kind, data)

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._close_file()

    def _close_file(self) -> None:
        file, self._file = self._file, None
        if file is not None:
            try:
                file.close()
            except OSError:
                pass

    def _open(self) -> None:
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.path = self.directory / f"radar-{stamp}-{os.getpid()}-{time.monotonic_ns() % 10**6:06d}.jsonl"
        self._file = self.path.open("x", encoding="utf-8")
        self._put("meta", {"version": 1, **self.meta})
        print(f"Radar recording: {self.path}", file=sys.stderr, flush=True)

    def _put(self, kind: str, data: dict) -> None:
        if self._lines % FREE_CHECK_LINES == 0 and shutil.disk_usage(self.directory).free < MIN_FREE_BYTES:
            raise OSError("less than 1 GiB of free disk space")
        line = {"type": kind, "logged_at": time.time(), "logged_mono": time.monotonic(), **data}
        self._file.write(json.dumps(line, ensure_ascii=False, separators=(",", ":")) + "\n")
        self._file.flush()
        self._lines += 1

    def _write(self, kind: str, data: dict, create: bool = False) -> None:
        with self._lock:
            if self._closed or self.error or (self._file is None and not create):
                return
            try:
                if self._file is None:
                    self._open()
                self._put(kind, data)
            except Exception as exc:
                self.error = f"{type(exc).__name__}: {exc}"
                self._close_file()
                print(f"Radar recording stopped: {self.error}", file=sys.stderr, flush=True)
