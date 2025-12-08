import threading, time, queue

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
                    if low.startswith("pressure:"):
                        try:
                            val = float(line.split(":", 1)[1].strip())
                            self.q.put({"type": "pressure", "value": val, "t": t})
                        except Exception:
                            self.q.put({"type": "log", "value": line, "t": t})
                    elif low.startswith("flow:"):
                        try:
                            val = float(line.split(":", 1)[1].strip())
                            self.q.put({"type": "flow", "value": val, "t": t})
                        except Exception:
                            self.q.put({"type": "log", "value": line, "t": t})
                    else:
                        self.q.put({"type": "log", "value": line, "t": t})
                else:
                    time.sleep(0.01)
            except Exception as e:
                self.q.put({"type": "log", "value": f"[Serial error] {e}", "t": time.time()})
                break
