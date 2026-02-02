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

    def run(self):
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
                                "type": "window",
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
            except Exception as e:
                self.q.put({"type": "log", "value": f"[Serial error] {e}", "t": time.time()})
                break
