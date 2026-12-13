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
MAX_PUMP_RPM = 150.0
PUMP_STEPS_PER_REV = 3200.0

# Pump/flow calibration and controller tuning. FLOW_PER_RPM is the primary
# value to update if the physical pump calibration changes.
FLOW_PER_RPM = 4.7  # uL/min produced per pump RPM
FLOW_SETPOINT_RAMP_RATE = 4.0  # uL/min per second
FLOW_CONTROL_INTERVAL_MS = 250
FLOW_FEEDBACK_GAIN_PER_SECOND = 0.5
FLOW_CONTROL_DEADBAND = 0.25  # uL/min
FLOW_SAMPLE_STALE_AFTER_S = 1.0
FLOW_HOLD_AVERAGE_WINDOW_S = 10.0
FLOW_HOLD_CONTROL_INTERVAL_S = 1.0
FLOW_ACTIVE_MIN_ABS_UL_MIN = 1.0
FLOW_SENSOR_ALARM_DELAY_S = 3.0
FLOW_NO_FLOW_DELAY_S = 3.0

# Conservative maintenance-mode PI tuning. Output corrections are limited to
# a fraction of the calibrated feedforward RPM and rate-limited separately.
FLOW_MAINTENANCE_KP = 0.03  # RPM per (uL/min) of error
FLOW_MAINTENANCE_KI = 0.003  # RPM per (uL/min * second)
FLOW_MAINTENANCE_DEADBAND = 1.0  # uL/min
FLOW_MAINTENANCE_RPM_SLEW_PER_S = 0.1
FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION = 0.25

CONNECTION_TEXT_DISCONNECTED = "#708090"  # slate gray
CONNECTION_TEXT_STANDBY = "#B8860B"       # dark yellow/gold for readability
CONNECTION_TEXT_LIVE = "#228B22"          # green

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
    arduino_stale_alarm: bool = False

    latest_active_flows: List[float] = field(default_factory=list)
    latest_valid_flows: List[float] = field(default_factory=list)
    latest_flow_monotonic: float = 0.0
    average_flow: Optional[float] = None
    average_flow_history: deque = field(default_factory=deque)

    pump_rpm: float = 0.0
    pump_running: bool = False
    flow_control_enabled: bool = False
    target_flow: float = 0.0
    ramped_flow_target: float = 0.0
    flow_control_sign: float = 1.0
    flow_control_last_monotonic: float = 0.0
    flow_control_last_adjust_monotonic: float = 0.0
    flow_hold_mode: bool = False
    flow_hold_window_ready: bool = False
    flow_settling_started_monotonic: float = 0.0
    flow_integral_rpm: float = 0.0
    flow_last_error: float = 0.0
    flow_sensor_missing_since: float = 0.0
    flow_near_zero_since: float = 0.0
    flow_no_flow_alarm: bool = False
    flow_alarm_active: bool = False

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
        self.wm_state("zoomed")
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

        # Keep the native ttk button appearance and vary only the connection
        # text color. Explicit state mappings prevent hover/pressed states from
        # reverting the text to the theme default.
        connection_style = ttk.Style(self)
        for style_name, text_color in (
            ("Connection.Disconnected.TButton", CONNECTION_TEXT_DISCONNECTED),
            ("Connection.Standby.TButton", CONNECTION_TEXT_STANDBY),
            ("Connection.Live.TButton", CONNECTION_TEXT_LIVE),
        ):
            connection_style.configure(style_name, foreground=text_color)
            connection_style.map(
                style_name,
                foreground=[
                    ("disabled", text_color),
                    ("pressed", text_color),
                    ("active", text_color),
                    ("!disabled", text_color),
                ],
            )

        # Ports row
        top = ttk.Frame(self); top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)
        ttk.Label(top, text="Arduino Port:").grid(row=0, column=0, sticky=tk.W, padx=4)
        self.arduino_combo = ttk.Combobox(top, state="readonly", width=40, values=[])
        self.arduino_combo.grid(row=0, column=1, sticky=tk.W, padx=4)
        self.var_arduino_status = tk.StringVar(value="Connect")
        self.btn_arduino_connection = ttk.Button(
            top,
            textvariable=self.var_arduino_status,
            command=self.toggle_arduino_connection,
            width=22,
            style="Connection.Disconnected.TButton",
        )
        self.btn_arduino_connection.grid(row=0, column=2, columnspan=2, sticky=tk.W, padx=4)
        ttk.Button(top, text="Refresh Ports", command=self.refresh_ports).grid(row=0, column=4, sticky=tk.W, padx=4)

        ttk.Label(top, text="Pump Port:").grid(row=1, column=0, sticky=tk.W, padx=4, pady=(4,0))
        self.pump_combo = ttk.Combobox(top, state="readonly", width=40, values=[])
        self.pump_combo.grid(row=1, column=1, sticky=tk.W, padx=4, pady=(4,0))
        self.var_pump_status = tk.StringVar(value="Connect")
        self.btn_pump_connection = ttk.Button(
            top,
            textvariable=self.var_pump_status,
            command=self.toggle_pump_connection,
            width=22,
            style="Connection.Disconnected.TButton",
        )
        self.btn_pump_connection.grid(row=1, column=2, columnspan=2, sticky=tk.W, padx=4, pady=(4,0))

        # Live readouts
        ro = ttk.Frame(self); ro.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(0,6))
        self.var_pump_speed = tk.StringVar(value="— rpm")
        self.var_average_flow = tk.StringVar(value="— uL/min")
        self.var_pressures = [tk.StringVar(value="— mmHg") for _ in range(self.pressure_count)]
        self.var_flows = [tk.StringVar(value="— uL/min") for _ in range(self.flow_count)]
        self.var_temp = tk.StringVar(value="— °C")
        labels = [("Pump speed:", self.var_pump_speed), ("Average flow:", self.var_average_flow), ("Temperature:", self.var_temp)]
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
            self.disable_flow_control("Pump direction changed")
            self.pump_direction_cw = not self.pump_direction_cw
            self.btn_pump_dir.configure(text=("Direction: Clockwise" if self.pump_direction_cw else "Direction: Counter-Clockwise"))
        self.btn_pump_dir = ttk.Button(pump_frame, text="Direction: Clockwise", command=_toggle_dir); self.btn_pump_dir.pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(pump_frame, text="Start", command=self.start_pump).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(pump_frame, text="Stop", command=self.stop_pump).pack(fill=tk.X, padx=4, pady=2)
        rpm_row = ttk.Frame(pump_frame); rpm_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(rpm_row, text="RPM:").pack(side=tk.LEFT)
        self.entry_rpm = ttk.Entry(rpm_row, width=7); self.entry_rpm.pack(side=tk.LEFT, padx=4)
        self.entry_rpm.bind("<Return>", lambda e: self.set_pump_rpm())
        ttk.Label(rpm_row, text="Flow target:").pack(side=tk.LEFT, padx=(6, 0))
        self.entry_flow_target = ttk.Entry(rpm_row, width=8); self.entry_flow_target.pack(side=tk.LEFT, padx=4)
        self.entry_flow_target.bind("<Return>", lambda e: self.set_flow_target())
        self.var_flow_control_status = tk.StringVar(value="Flow control: Off")
        ttk.Label(pump_frame, textvariable=self.var_flow_control_status, wraplength=270).pack(fill=tk.X, padx=4, pady=2)

        actions = ttk.LabelFrame(right, text="Actions")
        actions.pack(fill=tk.X, padx=2, pady=4)
        self.btn_record = ttk.Button(actions, text="Start Recording", command=self.toggle_recording); self.btn_record.pack(fill=tk.X, padx=4, pady=2)
        self.smooth_var = tk.BooleanVar(value=False)
        ttk.Button(actions, text="Reset Plots", command=self.reset_plots).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(actions, text="Clear Log", command=lambda: self.log_text.delete('1.0', tk.END)).pack(fill=tk.X, padx=4, pady=2)
        ttk.Checkbutton(actions, text="5-point Moving Average (flows only)", variable=self.smooth_var, command=self.on_toggle_smooth).pack(fill=tk.X, padx=4, pady=2)

        log_frame = ttk.LabelFrame(right, text="Log"); log_frame.pack(fill=tk.BOTH, expand=True, padx=2, pady=4)
        self.log_text = tk.Text(log_frame, width=42, height=18, wrap="word"); self.log_text.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        self.refresh_ports()
        self.after(50, self.drain_queue)
        self.after(FLOW_CONTROL_INTERVAL_MS, self.flow_control_tick)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---- helpers ----
    def toggle_arduino_connection(self):
        ser = self.state.arduino_ser
        if ser and getattr(ser, "is_open", False):
            self.disconnect_arduino()
        else:
            self.connect_arduino()

    def toggle_pump_connection(self):
        if self.state.pump.is_ready():
            self.disconnect_pump()
        else:
            self.connect_pump()

    def refresh_ports(self):
        ports = list_serial_ports()
        values = [f"{p.device} - {p.description}" for p in ports]
        devices = [p.device for p in ports]
        self.arduino_combo["values"] = values
        self.pump_combo["values"] = values
        ard_saved = self.cfg.get("arduino_port")
        pump_saved = self.cfg.get("pump_port")
        if ard_saved in devices:
            self.arduino_combo.current(devices.index(ard_saved))
        elif values:
            self.arduino_combo.current(0)
        else:
            self.arduino_combo.set("")
        if pump_saved in devices:
            self.pump_combo.current(devices.index(pump_saved))
        elif values: 
            self.pump_combo.current(0)
        else:
            self.pump_combo.set("")

    def connect_arduino(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial"); return
        port = self.arduino_combo.get().split(" - ", 1)[0].strip()
        if not port: messagebox.showwarning("Select Port", "Please select an Arduino COM port."); return
        try:
            if self.state.arduino_ser or (self.state.worker and self.state.worker.is_alive()):
                self.disconnect_arduino()
            self.state.arduino_ser = serial.Serial(port, BAUD_ARDUINO, timeout=0.05)
            self.state.t0 = time.time()
            self.state.last_data_monotonic = 0.0
            self.state.last_worker_error = ""
            self.state.arduino_stale_alarm = False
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
            try:
                self.state.stop_event.set()
                if self.state.arduino_ser and self.state.arduino_ser.is_open:
                    self.state.arduino_ser.close()
            except Exception:
                pass
            self.state.arduino_ser = None
            self.state.worker = None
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
        self.state.arduino_stale_alarm = False
        self._set_arduino_status("Arduino: Disconnected")
        self.log("Disconnected Arduino.")

    def connect_pump(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial"); return
        port = self.pump_combo.get().split(" - ", 1)[0].strip()
        if not port: messagebox.showwarning("Select Port", "Please select a Pump COM port."); return
        try:
            if self.state.pump_ser:
                self.disconnect_pump()
            self.state.pump_ser = serial.Serial(port, BAUD_PUMP, timeout=0.05)
            self.state.pump.attach(self.state.pump_ser)
            self.state.pump_rpm = 0.0
            self.state.pump_running = False
            self.var_pump_speed.set("0.00 rpm")
            self._set_pump_status("Pump: Connected")
            self.log(f"Connected Pump on {port}.")
            self.cfg["pump_port"] = port; save_config(self.cfg)
        except Exception as e:
            try:
                if self.state.pump_ser and self.state.pump_ser.is_open:
                    self.state.pump_ser.close()
            except Exception:
                pass
            self.state.pump_ser = None
            self.state.pump.attach(None)
            self._set_pump_status("Pump: Connection failed")
            messagebox.showerror("Connection Error", str(e))

    def disconnect_pump(self):
        self.disable_flow_control("Pump disconnected")
        try:
            if self.state.pump_ser and self.state.pump_ser.is_open: self.state.pump_ser.close()
        except Exception: pass
        self.state.pump_ser = None
        self.state.pump.attach(None)
        self.state.pump_running = False
        self.var_pump_speed.set("— rpm")
        self._set_pump_status("Pump: Disconnected")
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
        if not math.isfinite(rpm):
            messagebox.showwarning("Input", "Enter a finite numeric RPM."); return
        self.disable_flow_control("Manual RPM selected")
        self._apply_pump_rpm(rpm, log_command=True)

    def _apply_pump_rpm(self, rpm: float, log_command: bool = False):
        rpm = max(0.0, min(MAX_PUMP_RPM, rpm))
        steps = int(rpm * (PUMP_STEPS_PER_REV / 60.0))
        self.state.pump.set_steps(steps)
        self.state.pump_rpm = rpm
        self.var_pump_speed.set(f"{rpm:.2f} rpm")
        if log_command:
            self.log(f"Pump command: X81E{steps} (from {rpm:.2f} rpm)")

    def start_pump(self, preserve_flow_control: bool = False):
        if not self.state.pump.is_ready():
            messagebox.showwarning("Pump", "Pump is not connected."); return False
        if not preserve_flow_control:
            self.disable_flow_control("Manual pump start")
        if self.pump_direction_cw:
            self.state.pump.start_forward(); self.log("Pump command: X81C+")
        else:
            self.state.pump.start_reverse(); self.log("Pump command: X81C-")
        self.state.pump_running = True
        self._set_pump_status("Pump: Live")
        return True

    def stop_pump(self):
        self.disable_flow_control("Pump stopped")
        if self.state.pump.is_ready():
            self.state.pump.stop()
            self.state.pump_running = False
            self._set_pump_status("Pump: Standby")
            self.log("Pump command: X81!")

    def disable_flow_control(self, reason: str = ""):
        was_enabled = self.state.flow_control_enabled
        self.state.flow_control_enabled = False
        self.state.flow_hold_mode = False
        self.state.flow_hold_window_ready = False
        self.state.average_flow_history.clear()
        self.state.flow_integral_rpm = 0.0
        self.state.flow_last_error = 0.0
        self.state.flow_sensor_missing_since = 0.0
        self.state.flow_near_zero_since = 0.0
        self.state.flow_no_flow_alarm = False
        self.state.flow_alarm_active = False
        self.var_flow_control_status.set("Flow control: Off")
        if was_enabled and reason:
            self.log(f"Automatic flow control disabled: {reason}.")

    def set_flow_target(self):
        if not self.state.pump.is_ready():
            messagebox.showwarning("Pump", "Pump is not connected."); return
        try:
            target = float(self.entry_flow_target.get().strip())
        except Exception:
            messagebox.showwarning("Input", "Enter a numeric flow target."); return
        if not math.isfinite(target):
            messagebox.showwarning("Input", "Enter a finite numeric flow target."); return

        modeled_limit = MAX_PUMP_RPM * FLOW_PER_RPM
        if abs(target) > modeled_limit:
            messagebox.showwarning(
                "Flow target",
                f"Target must be between {-modeled_limit:.1f} and {modeled_limit:.1f} uL/min.",
            )
            return

        current_average = self._fresh_average_flow()
        self.state.target_flow = target
        self.state.ramped_flow_target = current_average if current_average is not None else 0.0
        if abs(target) > FLOW_CONTROL_DEADBAND:
            self.state.flow_control_sign = 1.0 if target > 0 else -1.0
        elif current_average is not None and abs(current_average) > FLOW_CONTROL_DEADBAND:
            self.state.flow_control_sign = 1.0 if current_average > 0 else -1.0
        self.state.flow_control_last_monotonic = time.monotonic()
        self.state.flow_control_last_adjust_monotonic = self.state.flow_control_last_monotonic
        self.state.flow_hold_mode = False
        self.state.flow_hold_window_ready = False
        self.state.flow_settling_started_monotonic = 0.0
        self.state.flow_integral_rpm = 0.0
        self.state.flow_last_error = 0.0
        self.state.flow_sensor_missing_since = 0.0
        self.state.flow_near_zero_since = 0.0
        self.state.flow_no_flow_alarm = False
        self.state.average_flow_history.clear()
        self.state.flow_control_enabled = True
        self.state.flow_alarm_active = False

        # Set the known speed before starting so a prior pump-controller value
        # cannot briefly run when automatic mode is submitted.
        self._apply_pump_rpm(self.state.pump_rpm)
        if not self.start_pump(preserve_flow_control=True):
            self.disable_flow_control("Pump failed to start")
            return
        self.var_flow_control_status.set(f"Flow control: Ramping to {target:.2f} uL/min")
        self.log(f"Automatic flow target set to {target:.2f} uL/min.")

    def _fresh_average_flow(self) -> Optional[float]:
        if not self.state.latest_active_flows or self.state.latest_flow_monotonic <= 0:
            return None
        if time.monotonic() - self.state.latest_flow_monotonic > FLOW_SAMPLE_STALE_AFTER_S:
            return None
        return self.state.average_flow

    def _calibrated_target_rpm(self) -> float:
        return max(0.0, min(MAX_PUMP_RPM, abs(self.state.target_flow) / FLOW_PER_RPM))

    def _moving_average_flow(self, now: Optional[float] = None) -> Optional[float]:
        if now is None:
            now = time.monotonic()
        cutoff = now - FLOW_HOLD_AVERAGE_WINDOW_S
        history = self.state.average_flow_history
        while history and history[0][0] < cutoff:
            history.popleft()
        if not history:
            return None
        return sum(value for _, value in history) / len(history)

    def flow_control_tick(self):
        self.after(FLOW_CONTROL_INTERVAL_MS, self.flow_control_tick)
        if not self.state.flow_control_enabled:
            return
        if not self.state.pump.is_ready():
            self.disable_flow_control("Pump disconnected")
            return

        now = time.monotonic()
        dt = max(0.0, min(1.0, now - self.state.flow_control_last_monotonic))
        self.state.flow_control_last_monotonic = now
        latest_average = self._fresh_average_flow()

        # A finite near-zero value still proves that a sensor is connected.
        # Only NaN/stale channels contribute to the missing-sensor alarm.
        if latest_average is None:
            if self.state.flow_sensor_missing_since <= 0:
                self.state.flow_sensor_missing_since = now
            missing_for = now - self.state.flow_sensor_missing_since
            if missing_for >= FLOW_SENSOR_ALARM_DELAY_S:
                if not self.state.flow_alarm_active:
                    self.log("ALARM: No active flow sensors; holding the last pump RPM.")
                self.state.flow_alarm_active = True
                self.var_flow_control_status.set(
                    f"ALARM: No active flow sensors — holding {self.state.pump_rpm:.2f} RPM"
                )
            else:
                self.var_flow_control_status.set(
                    f"Flow sensors unavailable ({missing_for:.1f}/{FLOW_SENSOR_ALARM_DELAY_S:.0f}s) "
                    f"— holding {self.state.pump_rpm:.2f} RPM"
                )
            return

        if self.state.flow_alarm_active:
            self.log("Active flow sensor readings restored; automatic control resumed.")
            if self.state.flow_hold_mode:
                self.state.flow_hold_mode = False
                self.state.flow_hold_window_ready = False
                self.state.average_flow_history.clear()
                self.state.flow_integral_rpm = 0.0
                self.state.flow_last_error = 0.0
        self.state.flow_alarm_active = False
        self.state.flow_sensor_missing_since = 0.0

        active_count = len(self.state.latest_active_flows)
        contributing_count = len(self.state.latest_valid_flows)
        target_is_nonzero = abs(self.state.target_flow) > FLOW_MAINTENANCE_DEADBAND
        if target_is_nonzero and contributing_count == 0:
            if self.state.flow_near_zero_since <= 0:
                self.state.flow_near_zero_since = now
            zero_for = now - self.state.flow_near_zero_since
            if zero_for >= FLOW_NO_FLOW_DELAY_S:
                calibrated_rpm = self._calibrated_target_rpm()
                if not self.state.flow_no_flow_alarm:
                    self.log(
                        f"No flow detected with {active_count} active sensor(s); "
                        f"holding calibrated target speed {calibrated_rpm:.2f} RPM."
                    )
                    # When flow returns, require a fresh settling window rather
                    # than reusing a 10-second history containing zero-flow data.
                    self.state.ramped_flow_target = self.state.target_flow
                    self.state.flow_hold_mode = False
                    self.state.flow_hold_window_ready = False
                    self.state.average_flow_history.clear()
                self.state.flow_no_flow_alarm = True
                self.state.flow_integral_rpm = 0.0
                self.state.flow_last_error = 0.0
                if abs(self.state.pump_rpm - calibrated_rpm) > 0.001:
                    self._apply_pump_rpm(calibrated_rpm)
                self.var_flow_control_status.set(
                    f"No flow detected — holding calibrated {calibrated_rpm:.2f} RPM"
                )
                return
        else:
            self.state.flow_near_zero_since = 0.0
            if self.state.flow_no_flow_alarm:
                self.log("Flow above the exclusion band; closed-loop control resumed.")
            self.state.flow_no_flow_alarm = False

        old_ramped = self.state.ramped_flow_target
        remaining = self.state.target_flow - old_ramped
        max_change = FLOW_SETPOINT_RAMP_RATE * dt
        if abs(remaining) <= max_change:
            new_ramped = self.state.target_flow
        else:
            new_ramped = old_ramped + math.copysign(max_change, remaining)
        self.state.ramped_flow_target = new_ramped
        at_target = abs(self.state.target_flow - new_ramped) <= FLOW_CONTROL_DEADBAND

        if abs(new_ramped) > FLOW_CONTROL_DEADBAND:
            control_sign = 1.0 if new_ramped > 0 else -1.0
            self.state.flow_control_sign = control_sign
        else:
            control_sign = self.state.flow_control_sign

        # Ramp mode uses the latest reading. Its feedforward component is
        # naturally limited by the 4 uL/min/s setpoint ramp.
        if not at_target:
            ramp_delta = new_ramped - old_ramped
            rpm_delta = control_sign * ramp_delta / FLOW_PER_RPM
            flow_error = new_ramped - latest_average
            if abs(flow_error) > FLOW_CONTROL_DEADBAND:
                rpm_delta += (
                    control_sign * flow_error / FLOW_PER_RPM
                    * FLOW_FEEDBACK_GAIN_PER_SECOND * dt
                )
            self._apply_pump_rpm(self.state.pump_rpm + rpm_delta)
            self.var_flow_control_status.set(
                f"Flow control: {new_ramped:.2f} → {self.state.target_flow:.2f} uL/min"
            )
            return

        if abs(self.state.target_flow) <= FLOW_CONTROL_DEADBAND:
            self._apply_pump_rpm(0.0)
            self.state.pump.stop()
            self.state.pump_running = False
            self._set_pump_status("Pump: Standby")
            self.disable_flow_control("Zero-flow target reached")
            return

        if not self.state.flow_hold_mode:
            # Apply only the final ramp increment and freeze this RPM while a
            # complete 10-second measurement window is collected.
            ramp_delta = new_ramped - old_ramped
            calibrated_rpm = self._calibrated_target_rpm()
            minimum_handoff_rpm = calibrated_rpm * (
                1.0 - FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION
            )
            maximum_handoff_rpm = calibrated_rpm * (
                1.0 + FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION
            )
            handoff_rpm = self.state.pump_rpm + control_sign * ramp_delta / FLOW_PER_RPM
            handoff_rpm = max(minimum_handoff_rpm, min(maximum_handoff_rpm, handoff_rpm))
            self._apply_pump_rpm(handoff_rpm)
            self.state.flow_hold_mode = True
            self.state.flow_hold_window_ready = False
            self.state.flow_settling_started_monotonic = now
            self.state.average_flow_history.clear()
            self.state.average_flow_history.append((now, latest_average))
            self.state.flow_control_last_adjust_monotonic = now
            self.state.flow_integral_rpm = 0.0
            self.state.flow_last_error = 0.0
            self.log(
                f"Flow target reached; holding RPM for a full "
                f"{FLOW_HOLD_AVERAGE_WINDOW_S:.0f}-second settling window."
            )
            self.var_flow_control_status.set(
                f"Flow control: Settling 0/{FLOW_HOLD_AVERAGE_WINDOW_S:.0f}s"
            )
            return

        average = self._moving_average_flow(now)
        if average is None:
            average = latest_average

        if not self.state.flow_hold_window_ready:
            settling_elapsed = now - self.state.flow_settling_started_monotonic
            self.var_flow_control_status.set(
                f"Flow control: Settling {min(settling_elapsed, FLOW_HOLD_AVERAGE_WINDOW_S):.1f}/"
                f"{FLOW_HOLD_AVERAGE_WINDOW_S:.0f}s (avg {average:.2f})"
            )
            if settling_elapsed < FLOW_HOLD_AVERAGE_WINDOW_S:
                return
            self.state.flow_hold_window_ready = True
            self.log("Settling window complete; bounded PI maintenance control enabled.")

        seconds_since_adjustment = now - self.state.flow_control_last_adjust_monotonic
        if seconds_since_adjustment < FLOW_HOLD_CONTROL_INTERVAL_S:
            return
        correction_dt = min(2.0, seconds_since_adjustment)
        self.state.flow_control_last_adjust_monotonic = now

        calibrated_rpm = self._calibrated_target_rpm()
        directional_error = control_sign * (self.state.target_flow - average)
        if abs(directional_error) <= FLOW_MAINTENANCE_DEADBAND:
            self.state.flow_last_error = directional_error
            self.var_flow_control_status.set(
                f"Flow control: Stable at {average:.2f} uL/min — {self.state.pump_rpm:.2f} RPM"
            )
            return

        if self.state.flow_last_error * directional_error < 0:
            self.state.flow_integral_rpm *= 0.5

        correction_limit = calibrated_rpm * FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION
        proportional_rpm = FLOW_MAINTENANCE_KP * directional_error
        candidate_integral = self.state.flow_integral_rpm + (
            FLOW_MAINTENANCE_KI * directional_error * correction_dt
        )
        candidate_integral = max(-correction_limit, min(correction_limit, candidate_integral))
        raw_correction = proportional_rpm + candidate_integral

        saturated_high = raw_correction > correction_limit and directional_error > 0
        saturated_low = raw_correction < -correction_limit and directional_error < 0
        if not (saturated_high or saturated_low):
            self.state.flow_integral_rpm = candidate_integral

        correction_rpm = proportional_rpm + self.state.flow_integral_rpm
        correction_rpm = max(-correction_limit, min(correction_limit, correction_rpm))
        desired_rpm = calibrated_rpm + correction_rpm
        desired_rpm = max(
            calibrated_rpm * (1.0 - FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION),
            min(
                calibrated_rpm * (1.0 + FLOW_MAINTENANCE_MAX_CORRECTION_FRACTION),
                desired_rpm,
            ),
        )
        desired_rpm = max(0.0, min(MAX_PUMP_RPM, desired_rpm))

        max_rpm_change = FLOW_MAINTENANCE_RPM_SLEW_PER_S * correction_dt
        requested_change = desired_rpm - self.state.pump_rpm
        rpm_change = max(-max_rpm_change, min(max_rpm_change, requested_change))
        self._apply_pump_rpm(self.state.pump_rpm + rpm_change)
        self.state.flow_last_error = directional_error

        self.var_flow_control_status.set(
            f"Flow control: Maintaining {self.state.target_flow:.2f}; "
            f"10 s avg {average:.2f}; {self.state.pump_rpm:.2f} RPM"
        )
        self.log(
            f"Flow control update: target={self.state.target_flow:.2f}, avg10s={average:.2f}, "
            f"error={directional_error:.2f}, baseRPM={calibrated_rpm:.2f}, "
            f"P={proportional_rpm:.3f}, I={self.state.flow_integral_rpm:.3f}, "
            f"RPM={self.state.pump_rpm:.2f}, active={active_count}, "
            f"contributing={contributing_count}, state=PI"
        )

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
        self.var_average_flow.set("— uL/min")
        self.state.latest_active_flows = []
        self.state.latest_valid_flows = []
        self.state.latest_flow_monotonic = 0.0
        self.state.average_flow = None
        self.state.average_flow_history.clear()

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

    @staticmethod
    def _active_flow_values(flows, flow_count: int) -> List[float]:
        """Return every finite reading; NaN slots represent undetected sensors."""
        return [
            float(flow) for flow in flows[:flow_count]
            if isinstance(flow, (int, float)) and math.isfinite(flow)
        ]

    @staticmethod
    def _contributing_flow_values(flows, flow_count: int) -> List[float]:
        """Return finite readings outside the configured ±1 uL/min exclusion band."""
        return [
            float(flow) for flow in flows[:flow_count]
            if (
                isinstance(flow, (int, float))
                and math.isfinite(flow)
                and abs(float(flow)) > FLOW_ACTIVE_MIN_ABS_UL_MIN
            )
        ]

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
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.log_text.insert(tk.END, f"[{timestamp}] {text}\n")
        self.log_text.see(tk.END)

    @staticmethod
    def _set_connection_button(button, variable, connection_state: str):
        if connection_state == "live":
            text = "Disconnect"
            style_name = "Connection.Live.TButton"
        elif connection_state == "standby":
            text = "Disconnect"
            style_name = "Connection.Standby.TButton"
        else:
            text = "Connect"
            style_name = "Connection.Disconnected.TButton"
        variable.set(text)
        button.configure(style=style_name)

    def _set_arduino_status(self, text: str):
        ser = self.state.arduino_ser
        if not (ser and getattr(ser, "is_open", False)):
            connection_state = "disconnected"
        elif text == "Arduino: Live":
            connection_state = "live"
        else:
            connection_state = "standby"
        self._set_connection_button(
            self.btn_arduino_connection,
            self.var_arduino_status,
            connection_state,
        )

    def _set_pump_status(self, text: str):
        if not self.state.pump.is_ready():
            connection_state = "disconnected"
        elif self.state.pump_running:
            connection_state = "live"
        else:
            connection_state = "standby"
        self._set_connection_button(
            self.btn_pump_connection,
            self.var_pump_status,
            connection_state,
        )

    def _update_arduino_health(self):
        ser = self.state.arduino_ser
        if not (ser and getattr(ser, "is_open", False)):
            self._set_arduino_status("Arduino: Disconnected")
            return

        if self.state.last_worker_error:
            self._set_arduino_status("Arduino: Standby")
            return

        if not (self.state.worker and self.state.worker.is_alive()):
            self._set_arduino_status("Arduino: Standby")
            return

        if self.state.last_data_monotonic <= 0:
            self._set_arduino_status("Arduino: Standby")
            return

        age = time.monotonic() - self.state.last_data_monotonic
        if age > DATA_STALE_AFTER_S:
            self._set_arduino_status("Arduino: Standby")
            if not self.state.arduino_stale_alarm:
                self.log(f"Arduino stale: no data received for {age:.1f} seconds.")
                self.state.arduino_stale_alarm = True
        else:
            if self.state.arduino_stale_alarm:
                self.log("Arduino data resumed after stale connection.")
                self.state.arduino_stale_alarm = False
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
                            self.log(f"Serial reader error; retrying: {detail}")
                        self.state.last_worker_error = detail or "Unknown serial error"
                    elif status == "recovered":
                        if self.state.last_worker_error:
                            self.log("Serial reader recovered.")
                        self.state.last_worker_error = ""
                    elif status == "started":
                        self.state.last_worker_error = ""
                    continue

                if mtype == "window":
                    sample_monotonic = time.monotonic()
                    self.state.last_data_monotonic = sample_monotonic
                    flows = msg.get("flows", [])
                    pressures = msg.get("pressures", [])
                    temp_val = msg.get("temp", None)
                    record_payload = {"ts": ts_iso}

                    active_flows = self._active_flow_values(flows, self.flow_count)
                    valid_flows = self._contributing_flow_values(flows, self.flow_count)
                    self.state.latest_active_flows = active_flows
                    self.state.latest_valid_flows = valid_flows
                    self.state.latest_flow_monotonic = sample_monotonic
                    if valid_flows:
                        average_flow = sum(valid_flows) / len(valid_flows)
                    elif active_flows:
                        # Connected sensors inside the ±1 uL/min exclusion band
                        # indicate zero flow, not missing sensors.
                        average_flow = 0.0
                    else:
                        average_flow = None

                    if average_flow is not None:
                        self.state.average_flow = average_flow
                        self.state.average_flow_history.append((sample_monotonic, average_flow))
                        moving_average = self._moving_average_flow(sample_monotonic)
                        displayed_average = (
                            moving_average
                            if self.state.flow_hold_mode and moving_average is not None
                            else average_flow
                        )
                        self.var_average_flow.set(f"{displayed_average:.2f} uL/min")
                    else:
                        self.state.average_flow = None
                        self.var_average_flow.set("— uL/min")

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

