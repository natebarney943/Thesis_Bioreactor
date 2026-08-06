import time, queue, threading
import os
import math
from collections import deque
from datetime import datetime
from dataclasses import dataclass, field
from typing import Optional, List
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

try:
    import serial
except Exception:
    serial = None

from .serial_worker import SerialWorker
from .arduino_protocol import send_single, send_distance, send_bpm
from .pump_driver import PumpDriver
from .ports import list_serial_ports, load_config, save_config
from .data_recorder import RecordingWriter

BAUD_ARDUINO = 115200
BAUD_PUMP = 9600
RECORD_BUCKET_MS = 100  # group events within this window into one CSV row
RECORDINGS_DIR = "Recordings"
PLOT_REFRESH_HZ = 10
DATA_STALE_AFTER_S = 2.0

@dataclass
class State:
    arduino_ser: Optional["serial.Serial"] = None
    pump_ser: Optional["serial.Serial"] = None
    pump: PumpDriver = field(default_factory=PumpDriver)
    t0: float = 0.0
    q: queue.Queue = field(default_factory=queue.Queue)
    stop_event: threading.Event = field(default_factory=threading.Event)
    worker: Optional[SerialWorker] = None
    last_data_monotonic: float = 0.0
    last_worker_error: str = ""

    recording: bool = False
    record_q: queue.Queue = field(default_factory=queue.Queue)
    record_thread: Optional[threading.Thread] = None
    record_stop: threading.Event = field(default_factory=threading.Event)

    smooth_enabled: bool = False
    smooth_window: int = 5

    pressure_t: List[deque] = field(default_factory=list)
    pressure_v: List[deque] = field(default_factory=list)
    flow_t: List[deque] = field(default_factory=list)
    flow_v: List[deque] = field(default_factory=list)

DEFAULT_PRESSURE_COUNT = 6
DEFAULT_FLOW_COUNT = 6
DEFAULT_ACTUATOR_COUNT = 3

class BioreactorApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Thesis Bioreactor")
        self.geometry("1180x780")
        self.state = State()
        self.cfg = load_config()
        self.pressure_count = self._get_count("pressure_sensors", DEFAULT_PRESSURE_COUNT)
        self.flow_count = self._get_count("flow_sensors", DEFAULT_FLOW_COUNT)
        self.actuator_count = self._get_count("linear_actuators", DEFAULT_ACTUATOR_COUNT)
        self.cfg.setdefault("pressure_sensors", self.pressure_count)
        self.cfg.setdefault("flow_sensors", self.flow_count)
        self.cfg.setdefault("linear_actuators", self.actuator_count)
        save_config(self.cfg)
        self._init_buffers()

        # Ports row
        top = ttk.Frame(self); top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)
        ttk.Label(top, text="Arduino Port:").grid(row=0, column=0, sticky=tk.W, padx=4)
        self.arduino_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.arduino_combo.grid(row=0, column=1, sticky=tk.W, padx=4)
        ttk.Button(top, text="Connect Arduino", command=self.connect_arduino).grid(row=0, column=2, sticky=tk.W, padx=4)
        ttk.Button(top, text="Disconnect Arduino", command=self.disconnect_arduino).grid(row=0, column=3, sticky=tk.W, padx=4)
        ttk.Button(top, text="Refresh Ports", command=self.refresh_ports).grid(row=0, column=4, sticky=tk.W, padx=4)
        self.var_arduino_status = tk.StringVar(value="Arduino: Disconnected")
        ttk.Label(top, textvariable=self.var_arduino_status).grid(row=0, column=5, sticky=tk.W, padx=(12, 4))

        ttk.Label(top, text="Pump Port:").grid(row=1, column=0, sticky=tk.W, padx=4, pady=(4,0))
        self.pump_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.pump_combo.grid(row=1, column=1, sticky=tk.W, padx=4, pady=(4,0))
        ttk.Button(top, text="Connect Pump", command=self.connect_pump).grid(row=1, column=2, sticky=tk.W, padx=4, pady=(4,0))
        ttk.Button(top, text="Disconnect Pump", command=self.disconnect_pump).grid(row=1, column=3, sticky=tk.W, padx=4, pady=(4,0))

        # Live readouts
        ro = ttk.Frame(self); ro.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(0,6))
        self.var_pump_speed = tk.StringVar(value="— rpm")
        self.var_pressures = [tk.StringVar(value="— mmHg") for _ in range(self.pressure_count)]
        self.var_flows = [tk.StringVar(value="— uL/min") for _ in range(self.flow_count)]
        self.var_temp = tk.StringVar(value="— °C")
        labels = [("Pump speed:", self.var_pump_speed), ("Temperature:", self.var_temp)]
        labels.append(("", None)) 
        labels.append(("", None))
        for idx in range(max(self.flow_count, self.pressure_count)):
            if idx < self.flow_count:
                labels.append((f"Flow {idx+1}:", self.var_flows[idx]))
            if idx < self.pressure_count:
                labels.append((f"Pressure {idx+1}:", self.var_pressures[idx]))
        pairs_per_row = 4
        for i, (text, var) in enumerate(labels):
            row = i // pairs_per_row
            col = (i % pairs_per_row) * 2
            ttk.Label(ro, text=text).grid(row=row, column=col, sticky=tk.W, padx=(0,4))
            ttk.Label(ro, textvariable=var).grid(row=row, column=col + 1, sticky=tk.W, padx=(0,12))

        # Plots (tabbed)
        mid = ttk.Frame(self); mid.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)
        left = ttk.Frame(mid); left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.plot_notebook = ttk.Notebook(left)
        self.plot_notebook.pack(fill=tk.BOTH, expand=True)
        self.pressure_axes = [None] * self.pressure_count
        self.flow_axes = [None] * self.flow_count
        self.plot_canvases = []
        self.plot_figures = []
        self.last_plot_draw = 0.0
        tabs_needed = max(self.pressure_count, self.flow_count)
        tabs_needed = int(math.ceil(tabs_needed / 3)) if tabs_needed > 0 else 1
        for tab_idx in range(tabs_needed):
            tab = ttk.Frame(self.plot_notebook)
            start = tab_idx * 3 + 1
            end = min(start + 2, max(self.pressure_count, self.flow_count))
            self.plot_notebook.add(tab, text=f"Plots {start}-{end}")
            fig = Figure(figsize=(7.5, 5.6), dpi=100)
            axes = fig.subplots(2, 3)
            for col in range(3):
                p_idx = tab_idx * 3 + col
                ax = axes[0][col]
                if p_idx < self.pressure_count:
                    ax.set_title(f"Pressure {p_idx+1} (mmHg)")
                    ax.set_ylabel("mmHg")
                    ax.grid(True)
                    self.pressure_axes[p_idx] = ax
                else:
                    ax.axis("off")
                f_idx = tab_idx * 3 + col
                axf = axes[1][col]
                if f_idx < self.flow_count:
                    axf.set_title(f"Flow {f_idx+1} (uL/min)")
                    axf.set_xlabel("Time (s)")
                    axf.set_ylabel("uL/min")
                    axf.grid(True)
                    self.flow_axes[f_idx] = axf
                else:
                    axf.axis("off")
            fig.tight_layout()
            canvas = FigureCanvasTkAgg(fig, master=tab)
            canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
            self.plot_figures.append(fig)
            self.plot_canvases.append(canvas)

        # Right column controls
        right = ttk.Frame(mid); right.pack(side=tk.RIGHT, fill=tk.Y, padx=6)

        stepper_frame = ttk.LabelFrame(right, text="Linear Actuators (Arduino)")
        stepper_frame.pack(fill=tk.X, padx=2, pady=4)
        self.actuator_notebook = ttk.Notebook(stepper_frame)
        self.actuator_notebook.pack(fill=tk.X, padx=4, pady=4)
        self.actuator_entries = []
        for idx in range(self.actuator_count):
            tab = ttk.Frame(self.actuator_notebook)
            self.actuator_notebook.add(tab, text=f"Actuator {idx+1}")
            ttk.Button(tab, text="Pulse", command=lambda i=idx: self.send_arduino_single(i, 'C')).pack(fill=tk.X, padx=4, pady=2)
            btn_forward = ttk.Button(tab, text="Forward")
            btn_forward.pack(fill=tk.X, padx=4, pady=2)
            btn_forward.bind('<ButtonPress-1>', lambda e, i=idx: self.send_arduino_single(i, 'F'))
            btn_forward.bind('<ButtonRelease-1>', lambda e, i=idx: self.send_arduino_single(i, 'S'))
            btn_backward = ttk.Button(tab, text="Backward")
            btn_backward.pack(fill=tk.X, padx=4, pady=2)
            btn_backward.bind('<ButtonPress-1>', lambda e, i=idx: self.send_arduino_single(i, 'B'))
            btn_backward.bind('<ButtonRelease-1>', lambda e, i=idx: self.send_arduino_single(i, 'S'))
            ttk.Button(tab, text="Stop", command=lambda i=idx: self.send_arduino_single(i, 'S')).pack(fill=tk.X, padx=4, pady=2)

            dist_row = ttk.Frame(tab); dist_row.pack(fill=tk.X, padx=4, pady=2)
            ttk.Label(dist_row, text="Distance:").pack(side=tk.LEFT)
            entry_dist = ttk.Entry(dist_row, width=10); entry_dist.pack(side=tk.LEFT, padx=4)
            entry_dist.bind("<Return>", lambda e, i=idx: self.send_distance(i))

            bpm_row = ttk.Frame(tab); bpm_row.pack(fill=tk.X, padx=4, pady=2)
            ttk.Label(bpm_row, text="BPM:").pack(side=tk.LEFT)
            entry_bpm = ttk.Entry(bpm_row, width=10); entry_bpm.pack(side=tk.LEFT, padx=4)
            entry_bpm.bind("<Return>", lambda e, i=idx: self.send_bpm(i))
            self.actuator_entries.append({"dist": entry_dist, "bpm": entry_bpm})

        pump_frame = ttk.LabelFrame(right, text="Pump Controls")
        pump_frame.pack(fill=tk.X, padx=2, pady=4)
        self.pump_direction_cw = True
        def _toggle_dir():
            self.pump_direction_cw = not self.pump_direction_cw
            self.btn_pump_dir.configure(text=("Direction: Clockwise" if self.pump_direction_cw else "Direction: Counter-Clockwise"))
        self.btn_pump_dir = ttk.Button(pump_frame, text="Direction: Clockwise", command=_toggle_dir); self.btn_pump_dir.pack(fill=tk.X, padx=4, pady=2)
        def _pump_start():
            if self.pump_direction_cw: self.state.pump.start_forward(); self.log("Pump command: X81C+")
            else: self.state.pump.start_reverse(); self.log("Pump command: X81C-")
        ttk.Button(pump_frame, text="Start", command=_pump_start).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(pump_frame, text="Stop", command=lambda: (self.state.pump.stop(), self.log("Pump command: X81!"))).pack(fill=tk.X, padx=4, pady=2)
        rpm_row = ttk.Frame(pump_frame); rpm_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(rpm_row, text="RPM:").pack(side=tk.LEFT)
        self.entry_rpm = ttk.Entry(rpm_row, width=10); self.entry_rpm.pack(side=tk.LEFT, padx=4)
        self.entry_rpm.bind("<Return>", lambda e: self.set_pump_rpm())

        actions = ttk.LabelFrame(right, text="Actions")
        actions.pack(fill=tk.X, padx=2, pady=4)
        self.btn_record = ttk.Button(actions, text="Start Recording", command=self.toggle_recording); self.btn_record.pack(fill=tk.X, padx=4, pady=2)
        self.smooth_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(actions, text="5-point Moving Average (flows only)", variable=self.smooth_var, command=self.on_toggle_smooth).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(actions, text="Reset Plots", command=self.reset_plots).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(actions, text="Clear Log", command=lambda: self.log_text.delete('1.0', tk.END)).pack(fill=tk.X, padx=4, pady=2)

        log_frame = ttk.LabelFrame(right, text="Log"); log_frame.pack(fill=tk.BOTH, expand=True, padx=2, pady=4)
        self.log_text = tk.Text(log_frame, width=42, height=18, wrap="word"); self.log_text.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        self.refresh_ports()
        self.after(50, self.drain_queue)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---- helpers ----
    def refresh_ports(self):
        ports = list_serial_ports()
        values = [p.device for p in ports]
        self.arduino_combo["values"] = values
        self.pump_combo["values"] = values
        ard_saved = self.cfg.get("arduino_port"); pump_saved = self.cfg.get("pump_port")
        if ard_saved in values: self.arduino_combo.set(ard_saved)
        elif values: self.arduino_combo.current(0)
        if pump_saved in values: self.pump_combo.set(pump_saved)
        elif values: self.pump_combo.current(0)

    def connect_arduino(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial"); return
        port = self.arduino_combo.get().strip()
        if not port: messagebox.showwarning("Select Port", "Please select an Arduino COM port."); return
        try:
            if self.state.arduino_ser or (self.state.worker and self.state.worker.is_alive()):
                self.disconnect_arduino()
            self.state.arduino_ser = serial.Serial(port, BAUD_ARDUINO, timeout=0.05)
            self.state.t0 = time.time()
            self.state.last_data_monotonic = 0.0
            self.state.last_worker_error = ""
            self.clear_buffers()
            self.state.stop_event.clear()
            self.state.worker = SerialWorker(
                self.state.arduino_ser,
                self.state.q,
                self.state.stop_event,
                pressure_count=self.pressure_count,
                flow_count=self.flow_count,
            )
            self.state.worker.start()
            self._set_arduino_status("Arduino: Connected — waiting for data")
            self.log(f"Connected Arduino on {port} @ {BAUD_ARDUINO} baud.")
            self.cfg["arduino_port"] = port; save_config(self.cfg)
        except Exception as e:
            self._set_arduino_status("Arduino: Connection failed")
            messagebox.showerror("Connection Error", str(e))

    def disconnect_arduino(self):
        try:
            self.state.stop_event.set()
            if self.state.worker and self.state.worker.is_alive(): self.state.worker.join(timeout=1.0)
        except Exception: pass
        try:
            if self.state.arduino_ser and self.state.arduino_ser.is_open: self.state.arduino_ser.close()
        except Exception: pass
        self.state.worker = None
        self.state.arduino_ser = None
        self.state.last_data_monotonic = 0.0
        self.state.last_worker_error = ""
        self._set_arduino_status("Arduino: Disconnected")
        self.log("Disconnected Arduino.")

    def connect_pump(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial"); return
        port = self.pump_combo.get().strip()
        if not port: messagebox.showwarning("Select Port", "Please select a Pump COM port."); return
        try:
            self.state.pump_ser = serial.Serial(port, BAUD_PUMP, timeout=0.05)
            self.state.pump.attach(self.state.pump_ser)
            self.var_pump_speed.set("— rpm")
            self.log(f"Connected Pump on {port}.")
            self.cfg["pump_port"] = port; save_config(self.cfg)
        except Exception as e:
            messagebox.showerror("Connection Error", str(e))

    def disconnect_pump(self):
        try:
            if self.state.pump_ser and self.state.pump_ser.is_open: self.state.pump_ser.close()
        except Exception: pass
        self.state.pump.attach(None)
        self.var_pump_speed.set("— rpm")
        self.log("Disconnected Pump.")

    def require_arduino(self)->bool:
        if not (self.state.arduino_ser and self.state.arduino_ser.is_open):
            messagebox.showwarning("Arduino", "Arduino is not connected.")
            return False
        return True

    def send_arduino_single(self, actuator_idx: int, c: str):
        if not self.require_arduino(): return
        send_single(self.state.arduino_ser, actuator_idx, c)

    def send_distance(self, actuator_idx: int):
        if not self.require_arduino(): return
        try: dist = float(self.actuator_entries[actuator_idx]["dist"].get().strip())
        except Exception: messagebox.showwarning("Input", "Enter a numeric distance."); return
        send_distance(self.state.arduino_ser, actuator_idx, dist)

    def send_bpm(self, actuator_idx: int):
        if not self.require_arduino(): return
        try: bpm = float(self.actuator_entries[actuator_idx]["bpm"].get().strip())
        except Exception: messagebox.showwarning("Input", "Enter a numeric BPM."); return
        send_bpm(self.state.arduino_ser, actuator_idx, bpm)

    def set_pump_rpm(self):
        if not self.state.pump.is_ready():
            messagebox.showwarning("Pump", "Pump is not connected."); return
        try: rpm = float(self.entry_rpm.get().strip())
        except Exception: messagebox.showwarning("Input", "Enter numeric RPM."); return
        rpm = max(0.0, min(150.0, rpm))
        steps = int(rpm * (3200.0/60.0))
        self.state.pump.set_steps(steps)
        self.var_pump_speed.set(f"{rpm:.2f} rpm")
        self.log(f"Pump command: X81E{steps} (from {rpm:.2f} rpm)")

    def toggle_recording(self):
        if not self.state.recording:
            timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M")
            base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
            recordings_dir = os.path.join(base_dir, RECORDINGS_DIR)
            os.makedirs(recordings_dir, exist_ok=True)
            path = os.path.join(recordings_dir, f"{timestamp}.csv")
            try:
                self.state.record_stop.clear()
                self.state.record_thread = RecordingWriter(path, self.state.record_q, self.state.record_stop)
                self.state.record_thread.start()
                self.state.recording = True
                self.btn_record.configure(text="Stop Recording")
                self.log(f"Recording started: {path}")
            except Exception as e:
                messagebox.showerror("Recording", f"Failed to start recording: {e}")
        else:
            try:
                self.state.record_stop.set()
                if self.state.record_thread and self.state.record_thread.is_alive():
                    self.state.record_thread.join(timeout=2.0)
            except Exception: pass
            self.state.record_thread = None
            self.state.recording = False
            self.btn_record.configure(text="Start Recording")
            self.log("Recording stopped.")

    def clear_buffers(self):
        for tdeque, vdeque in zip(self.state.pressure_t, self.state.pressure_v):
            tdeque.clear(); vdeque.clear()
        for tdeque, vdeque in zip(self.state.flow_t, self.state.flow_v):
            tdeque.clear(); vdeque.clear()
        for var in self.var_pressures:
            var.set("— mmHg")
        for var in self.var_flows:
            var.set("— uL/min")
        self.var_temp.set("— °C")

    def on_toggle_smooth(self):
        self.state.smooth_enabled = bool(self.smooth_var.get())

    # --- smoothing helpers ---
    @staticmethod
    def _smooth(vals: List[float], w: int)->List[float]:
        if w <= 1 or len(vals) < 2: return vals
        out = []
        for i in range(len(vals)):
            a = max(0, i - (w-1) + 1); b = i+1
            seg = vals[a:b]
            out.append(sum(seg)/len(seg))
        return out

    def _avg_tail(self, vals: List[float], n: int)->float:
        if not vals: return float('nan')
        if n <= 1 or len(vals) <= 1: return vals[-1]
        m = max(0, len(vals)-n)
        seg = vals[m:]
        return sum(seg)/len(seg)

    def _format_bucket_ts(self, t_epoch: float) -> str:
        bucket_s = RECORD_BUCKET_MS / 1000.0
        q = int(t_epoch / bucket_s) * bucket_s
        return datetime.fromtimestamp(q).isoformat(timespec="milliseconds")

    def _trim_window(self, tdeque, vdeque):
        if not tdeque: return
        tmax = tdeque[-1]
        while tdeque and (tmax - tdeque[0] > 60.0):
            tdeque.popleft(); vdeque.popleft()

    def reset_plots(self):
        self.state.t0 = time.time()
        self.clear_buffers()
        for idx, ax in enumerate(self.pressure_axes):
            if ax is None:
                continue
            ax.clear(); ax.grid(True)
            ax.set_title(f"Pressure {idx+1} (mmHg)")
            ax.set_ylabel("mmHg")
        for idx, ax in enumerate(self.flow_axes):
            if ax is None:
                continue
            ax.clear(); ax.grid(True)
            ax.set_title(f"Flow {idx+1} (uL/min)")
            ax.set_xlabel("Time (s)")
            ax.set_ylabel("uL/min")
        for canvas in self.plot_canvases:
            canvas.draw_idle()

    def log(self, text: str):
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)

    def _set_arduino_status(self, text: str):
        if self.var_arduino_status.get() != text:
            self.var_arduino_status.set(text)

    def _update_arduino_health(self):
        ser = self.state.arduino_ser
        if not (ser and getattr(ser, "is_open", False)):
            self._set_arduino_status("Arduino: Disconnected")
            return

        if self.state.last_worker_error:
            self._set_arduino_status("Arduino: Reader error — retrying")
            return

        if not (self.state.worker and self.state.worker.is_alive()):
            self._set_arduino_status("Arduino: Reader stopped")
            return

        if self.state.last_data_monotonic <= 0:
            self._set_arduino_status("Arduino: Connected — waiting for data")
            return

        age = time.monotonic() - self.state.last_data_monotonic
        if age > DATA_STALE_AFTER_S:
            self._set_arduino_status(f"Arduino: Stale — no data for {age:.1f}s")
        else:
            self._set_arduino_status("Arduino: Live")

    def drain_queue(self):
        # Schedule the next health check first. Even an unexpected malformed
        # message or plotting error cannot permanently stop queue monitoring.
        self.after(50, self.drain_queue)
        updated = False
        t_now = time.time()
        try:
            while True:
                msg = self.state.q.get_nowait()
                t_rel = msg.get("t", t_now) - self.state.t0
                ts_iso = self._format_bucket_ts(msg.get("t", t_now))
                mtype = msg.get("type")
                val = msg.get("value")

                if mtype == "worker_status":
                    status = msg.get("status", "")
                    detail = str(msg.get("detail", ""))
                    if status == "error":
                        if detail != self.state.last_worker_error:
                            self.log(f"[Serial reader error; retrying] {detail}")
                        self.state.last_worker_error = detail or "Unknown serial error"
                    elif status == "recovered":
                        if self.state.last_worker_error:
                            self.log("Serial reader recovered.")
                        self.state.last_worker_error = ""
                    elif status == "started":
                        self.state.last_worker_error = ""
                    continue

                if mtype == "window":
                    self.state.last_data_monotonic = time.monotonic()
                    flows = msg.get("flows", [])
                    pressures = msg.get("pressures", [])
                    temp_val = msg.get("temp", None)
                    record_payload = {"ts": ts_iso}

                    for idx, val in enumerate(pressures):
                        if idx >= self.pressure_count:
                            break
                        if val is None or (isinstance(val, float) and math.isnan(val)):
                            continue
                        self.state.pressure_t[idx].append(t_rel); self.state.pressure_v[idx].append(val)
                        self._trim_window(self.state.pressure_t[idx], self.state.pressure_v[idx])
                        self.var_pressures[idx].set(f"{val:.2f} mmHg")
                        record_payload[f"pressure{idx+1}"] = f"{val:.6g}"
                        updated = True

                    for idx, val in enumerate(flows):
                        if idx >= self.flow_count:
                            break
                        if val is None or (isinstance(val, float) and math.isnan(val)):
                            continue
                        self.state.flow_t[idx].append(t_rel); self.state.flow_v[idx].append(val)
                        self._trim_window(self.state.flow_t[idx], self.state.flow_v[idx])
                        display_val = val
                        if self.state.smooth_enabled:
                            display_val = self._avg_tail(list(self.state.flow_v[idx]), self.state.smooth_window)
                        self.var_flows[idx].set(f"{display_val:.2f} uL/min")
                        record_payload[f"flow{idx+1}"] = f"{val:.6g}"
                        updated = True

                    if temp_val is not None and not (isinstance(temp_val, float) and math.isnan(temp_val)):
                        self.var_temp.set(f"{temp_val:.2f} °C")
                        record_payload["tempC"] = f"{temp_val:.6g}"

                    if self.state.recording and len(record_payload) > 1:
                        self.state.record_q.put(record_payload)

                elif isinstance(mtype, str) and mtype.startswith("pressure"):
                    self.state.last_data_monotonic = time.monotonic()
                    try:
                        idx = int(mtype.replace("pressure", "")) - 1
                    except ValueError:
                        idx = -1
                    if 0 <= idx < self.pressure_count:
                        self.state.pressure_t[idx].append(t_rel); self.state.pressure_v[idx].append(val)
                        self._trim_window(self.state.pressure_t[idx], self.state.pressure_v[idx])
                        self.var_pressures[idx].set(f"{val:.2f} mmHg")
                        if self.state.recording:
                            self.state.record_q.put({"ts": ts_iso, f"pressure{idx+1}": f"{val:.6g}"})
                        updated = True

                elif isinstance(mtype, str) and mtype.startswith("flow"):
                    self.state.last_data_monotonic = time.monotonic()
                    try:
                        idx = int(mtype.replace("flow", "")) - 1
                    except ValueError:
                        idx = -1
                    if 0 <= idx < self.flow_count:
                        self.state.flow_t[idx].append(t_rel); self.state.flow_v[idx].append(val)
                        self._trim_window(self.state.flow_t[idx], self.state.flow_v[idx])
                        display_val = val
                        if self.state.smooth_enabled:
                            display_val = self._avg_tail(list(self.state.flow_v[idx]), self.state.smooth_window)
                        self.var_flows[idx].set(f"{display_val:.2f} uL/min")
                        if self.state.recording:
                            self.state.record_q.put({"ts": ts_iso, f"flow{idx+1}": f"{val:.6g}"})
                        updated = True

                elif mtype == "temp1":
                    self.state.last_data_monotonic = time.monotonic()
                    self.var_temp.set(f"{val:.2f} °C")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "tempC": f"{val:.6g}"})

                else:
                    self.log(str(msg.get("value","")))
        except queue.Empty:
            pass

        self._update_arduino_health()

        refresh_interval = 1.0 / PLOT_REFRESH_HZ
        if updated and (t_now - self.last_plot_draw) >= refresh_interval:
            def series(tdeque, vdeque, do_smooth: bool):
                t = list(tdeque); v = list(vdeque)
                if do_smooth and self.state.smooth_enabled:
                    v = self._smooth(v, self.state.smooth_window)
                return t, v

            for idx, ax in enumerate(self.pressure_axes):
                if ax is None:
                    continue
                ax.clear(); ax.set_title(f"Pressure {idx+1} (mmHg)"); ax.set_ylabel("mmHg"); ax.grid(True)
                t, v = series(self.state.pressure_t[idx], self.state.pressure_v[idx], False)
                if t: ax.plot(t, v)

            for idx, ax in enumerate(self.flow_axes):
                if ax is None:
                    continue
                ax.clear(); ax.set_title(f"Flow {idx+1} (uL/min)"); ax.set_xlabel("Time (s)"); ax.set_ylabel("uL/min"); ax.grid(True)
                t, v = series(self.state.flow_t[idx], self.state.flow_v[idx], True)
                if t: ax.plot(t, v)

            for canvas in self.plot_canvases:
                canvas.draw_idle()
            self.last_plot_draw = t_now

    def on_close(self):
        try:
            if self.state.recording:
                self.state.record_stop.set()
                if self.state.record_thread and self.state.record_thread.is_alive():
                    self.state.record_thread.join(timeout=2.0)
        except Exception: pass
        try: self.disconnect_arduino()
        except Exception: pass
        try: self.disconnect_pump()
        except Exception: pass
        self.destroy()

    def _get_count(self, key: str, default: int)->int:
        try:
            value = int(self.cfg.get(key, default))
        except Exception:
            value = default
        return max(1, value)

    def _init_buffers(self)->None:
        self.state.pressure_t = [deque() for _ in range(self.pressure_count)]
        self.state.pressure_v = [deque() for _ in range(self.pressure_count)]
        self.state.flow_t = [deque() for _ in range(self.flow_count)]
        self.state.flow_v = [deque() for _ in range(self.flow_count)]

def main():
    app = BioreactorApp()
    app.mainloop()

if __name__ == "__main__":
    main()

