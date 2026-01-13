import threading, time, queue

TOKENS = {
    **{f"pressure{i}:": f"pressure{i}" for i in range(1, 7)},
    **{f"flow{i}:": f"flow{i}" for i in range(1, 7)},
    "temperature1:": "temp1",
}

class SerialWorker(threading.Thread):
    def __init__(self, ser, out_queue: queue.Queue, stop_event: threading.Event, name: str = "SerialWorker"):
        super().__init__(daemon=True, name=name)
        self.ser = ser
        self.q = out_queue
        self.stop_event = stop_event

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
