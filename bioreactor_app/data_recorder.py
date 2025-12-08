from __future__ import annotations

import csv
import os
import queue
import threading
from typing import Optional, Iterable

class RecordingWriter(threading.Thread):
    """Append-only CSV writer consuming rows from a queue without blocking the GUI."""
    HEADER: Iterable[str] = ("timestamp_iso", "pressure_mmHg", "flow_uL_min")

    def __init__(self, filepath: str, q: "queue.Queue[list[str]]", stop_evt: threading.Event, idle_timeout_s: float = 0.5) -> None:
        super().__init__(daemon=True, name="RecordingWriter")
        self.filepath = filepath
        self.q = q
        self.stop_evt = stop_evt
        self.idle_timeout_s = idle_timeout_s
        self._f: Optional[object] = None
        self._writer: Optional[csv.writer] = None

    def run(self) -> None:
        try:
            self._open()
            self._loop()
        finally:
            self._close()

    def _open(self) -> None:
        is_new = not os.path.exists(self.filepath)
        self._f = open(self.filepath, "a", newline="", encoding="utf-8")
        self._writer = csv.writer(self._f)
        if is_new or os.path.getsize(self.filepath) == 0:
            self._writer.writerow(self.HEADER)
            self._f.flush()

    def _loop(self) -> None:
        import time
        assert self._f is not None and self._writer is not None
        while not self.stop_evt.is_set():
            wrote_any = False
            try:
                row = self.q.get(timeout=self.idle_timeout_s)
                self._writer.writerow(row); wrote_any = True
                while True:
                    try:
                        row = self.q.get_nowait()
                        self._writer.writerow(row); wrote_any = True
                    except queue.Empty:
                        break
            except queue.Empty:
                pass
            if wrote_any or self.idle_timeout_s > 0:
                self._f.flush()

    def _close(self) -> None:
        try:
            if self._f:
                self._f.flush(); self._f.close()
        except Exception:
            pass
        self._f = None
        self._writer = None
