import threading, time, queue

TOKENS = {
    **{f"pressure{i}:": f"pressure{i}" for i in range(1, 7)},
    **{f"flow{i}:": f"flow{i}" for i in range(1, 7)},
    "temperature1:": "temp1",
}

class SerialWorker(threading.Thread):
    def __init__(self, ser, out_queue: queue.Queue, stop_event: threading.Event, pressure_count: int = 6, flow_count: int = 6, name: str = "SerialWorker"):
        super().__init__(daemon=True, name=name)
        self.ser = ser
        self.q = out_queue
        self.stop_event = stop_event
        self.pressure_count = pressure_count
        self.flow_count = flow_count

    def _report_status(self, status: str, detail: str = "", consecutive_errors: int = 0):
        self.q.put({
            "type": "worker_status",
            "status": status,
            "detail": detail,
            "consecutive_errors": consecutive_errors,
            "t": time.time(),
        })

    def run(self):
        consecutive_errors = 0
        last_reported_error = ""
        last_error_report_time = 0.0
        self._report_status("started")
        try:
            while not self.stop_event.is_set():
              try:
                if self.ser.in_waiting > 0:
                    raw = self.ser.readline()
                    t = time.time()
                    try:
                        line = raw.decode(errors="ignore").strip()
                    except Exception:
                        line = str(raw).strip()
                    if not line:
                        continue
                    low = line.lower()
                    if low.startswith("data:"):
                        payload = line.split(":", 1)[1].strip()
                        parts = [p.strip() for p in payload.split(",") if p.strip() != ""]
                        values = []
                        for part in parts:
                            try:
                                values.append(float(part))
                            except Exception:
                                values.append(float("nan"))
                        expected = self.flow_count + self.pressure_count
                        if len(values) >= expected:
                            flows = values[:self.flow_count]
                            pressures = values[self.flow_count:self.flow_count + self.pressure_count]
                            temp_val = values[expected] if len(values) > expected else None
                            self.q.put({
                                "type": "window", "received": time.monotonic(),
                                "flows": flows,
                                "pressures": pressures,
                                "temp": temp_val,
                                "t": t,
                            })
                        else:
                            self.q.put({"type": "log", "value": line, "t": t})
                        continue
                    if low.startswith("temperature") and not low.startswith("temperature1:"):
                        continue
                    handled = False
                    for key, mtype in TOKENS.items():
                        if low.startswith(key):
                            try:
                                val_str = line.split(":", 1)[1].strip()
                                val = float(val_str)
                                self.q.put({"type": mtype, "value": val, "t": t})
                            except Exception:
                                self.q.put({"type": "log", "value": line, "t": t})
                            handled = True
                            break
                    if not handled:
                        self.q.put({"type": "log", "value": line, "t": t})
                else:
                    time.sleep(0.01)
                if consecutive_errors:
                    self._report_status("recovered", consecutive_errors=consecutive_errors)
                    consecutive_errors = 0
                    last_reported_error = ""
              except Exception as e:
                if self.stop_event.is_set():
                    break

                consecutive_errors += 1
                detail = f"{type(e).__name__}: {e}"
                now = time.monotonic()
                # Report immediately, then only when the error changes or every
                # five seconds so a disconnected cable cannot flood the GUI queue.
                if detail != last_reported_error or (now - last_error_report_time) >= 5.0:
                    self._report_status("error", detail, consecutive_errors)
                    last_reported_error = detail
                    last_error_report_time = now

                # A transient driver/USB error no longer kills the only reader.
                # stop_event.wait keeps disconnect/exit responsive during backoff.
                backoff_s = min(0.1 * (2 ** min(consecutive_errors - 1, 4)), 2.0)
                self.stop_event.wait(backoff_s)
        finally:
            self._report_status("stopped")
