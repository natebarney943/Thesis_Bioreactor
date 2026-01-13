from __future__ import annotations
import csv, os, queue, threading, time
from typing import Optional, Dict, Any

HEADER = (
    "timestamp_iso",
    "pressure1_mmHg","pressure2_mmHg","pressure3_mmHg","pressure4_mmHg","pressure5_mmHg","pressure6_mmHg",
    "flow1_uL_min","flow2_uL_min","flow3_uL_min","flow4_uL_min","flow5_uL_min","flow6_uL_min",
    "tempC",
)

class RecordingWriter(threading.Thread):
    """Consumes dict messages and writes grouped rows by timestamp (ms-bucketed)."""
    def __init__(self, filepath: str, q: "queue.Queue[dict]", stop_evt: threading.Event, idle_timeout_s: float = 0.5)->None:
        super().__init__(daemon=True, name="RecordingWriter")
        self.filepath = filepath
        self.q = q
        self.stop_evt = stop_evt
        self.idle_timeout_s = idle_timeout_s
        self._fh = None
        self._writer = None
        self._current_ts: Optional[str] = None
        self._row_accum: Dict[str, Any] = {}

    def open(self):
        exists = os.path.exists(self.filepath) and os.path.getsize(self.filepath) > 0
        self._fh = open(self.filepath, "a", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fh)
        if not exists:
            self._writer.writerow(HEADER)
            self._fh.flush()

    def flush_row(self):
        if not self._row_accum:
            return
        row = [self._row_accum.get("ts","")]
        for idx in range(1, 7):
            row.append(self._row_accum.get(f"pressure{idx}",""))
        for idx in range(1, 7):
            row.append(self._row_accum.get(f"flow{idx}",""))
        row.append(self._row_accum.get("tempC",""))
        self._writer.writerow(row)
        self._fh.flush()
        self._row_accum.clear()
        self._current_ts = None

    def run(self):
        self.open()
        last_put = time.time()
        try:
            while not self.stop_evt.is_set():
                try:
                    msg = self.q.get(timeout=0.1)
                    last_put = time.time()
                    ts = msg.get("ts")
                    if ts is None:
                        continue
                    if self._current_ts is None:
                        self._current_ts = ts
                    if ts != self._current_ts:
                        self.flush_row()
                        self._current_ts = ts
                    for k in (
                        "pressure1","pressure2","pressure3","pressure4","pressure5","pressure6",
                        "flow1","flow2","flow3","flow4","flow5","flow6",
                        "tempC",
                    ):
                        if k in msg and msg[k] is not None:
                            self._row_accum[k] = msg[k]
                    self._row_accum["ts"] = ts
                except queue.Empty:
                    if (time.time() - last_put) > self.idle_timeout_s:
                        self.flush_row()
        finally:
            try:
                self.flush_row()
            except Exception:
                pass
            try:
                if self._fh: self._fh.close()
            except Exception:
                pass
