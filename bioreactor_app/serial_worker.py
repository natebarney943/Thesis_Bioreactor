import threading, time, queue

TOKENS = {
    "pressure1:": "pressure1",
    "pressure2:": "pressure2",
    "flow1:": "flow1",
    "flow2:": "flow2",
    "temperature1:": "temp1",
    "temperature2:": "temp2",
    "pressure:": "pressure",
    "flow:": "flow",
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
