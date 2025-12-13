import os, time, queue, threading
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

@dataclass
class State:
    arduino_ser: Optional["serial.Serial"] = None
    pump_ser: Optional["serial.Serial"] = None
    pump: PumpDriver = field(default_factory=PumpDriver)
    t0: float = 0.0
    q: queue.Queue = field(default_factory=queue.Queue)
    stop_event: threading.Event = field(default_factory=threading.Event)
    worker: Optional[SerialWorker] = None

    recording: bool = False
    record_q: queue.Queue = field(default_factory=queue.Queue)
    record_thread: Optional[threading.Thread] = None
    record_stop: threading.Event = field(default_factory=threading.Event)

    smooth_enabled: bool = False
    smooth_window: int = 5

    pressure1_t: deque = field(default_factory=lambda: deque())
    pressure1_v: deque = field(default_factory=lambda: deque())
    pressure2_t: deque = field(default_factory=lambda: deque())
    pressure2_v: deque = field(default_factory=lambda: deque())
    flow1_t: deque = field(default_factory=lambda: deque())
    flow1_v: deque = field(default_factory=lambda: deque())
    flow2_t: deque = field(default_factory=lambda: deque())
    flow2_v: deque = field(default_factory=lambda: deque())

class BioreactorApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Thesis Bioreactor")
        self.geometry("1180x780")
        self.state = State()
        self.cfg = load_config()

        # Ports row
        top = ttk.Frame(self); top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)
        ttk.Label(top, text="Arduino Port:").grid(row=0, column=0, sticky=tk.W, padx=4)
        self.arduino_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.arduino_combo.grid(row=0, column=1, sticky=tk.W, padx=4)
        ttk.Button(top, text="Connect Arduino", command=self.connect_arduino).grid(row=0, column=2, sticky=tk.W, padx=4)
        ttk.Button(top, text="Disconnect Arduino", command=self.disconnect_arduino).grid(row=0, column=3, sticky=tk.W, padx=4)
        ttk.Button(top, text="Refresh Ports", command=self.refresh_ports).grid(row=0, column=4, sticky=tk.W, padx=4)

        ttk.Label(top, text="Pump Port:").grid(row=1, column=0, sticky=tk.W, padx=4, pady=(4,0))
        self.pump_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.pump_combo.grid(row=1, column=1, sticky=tk.W, padx=4, pady=(4,0))
        ttk.Button(top, text="Connect Pump", command=self.connect_pump).grid(row=1, column=2, sticky=tk.W, padx=4, pady=(4,0))
        ttk.Button(top, text="Disconnect Pump", command=self.disconnect_pump).grid(row=1, column=3, sticky=tk.W, padx=4, pady=(4,0))

        # Live readouts
        ro = ttk.Frame(self); ro.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(0,6))
        self.var_pump_speed = tk.StringVar(value="— rpm")
        self.var_p1 = tk.StringVar(value="— mmHg")
        self.var_p2 = tk.StringVar(value="— mmHg")
        self.var_f1 = tk.StringVar(value="— uL/min")
        self.var_f2 = tk.StringVar(value="— uL/min")
        self.var_temp = tk.StringVar(value="— °C")
        labels = [
            ("Pump speed:", self.var_pump_speed),
            ("Pressure 1:", self.var_p1),
            ("Pressure 2:", self.var_p2),
            ("Flow 1:", self.var_f1),
            ("Flow 2:", self.var_f2),
            ("Temperature:", self.var_temp),
        ]
        col=0
        for text, var in labels:
            ttk.Label(ro, text=text).grid(row=0, column=col, sticky=tk.W, padx=(0,4)); col+=1
            ttk.Label(ro, textvariable=var).grid(row=0, column=col, sticky=tk.W, padx=(0,12)); col+=1

        # Plots (2x2)
        mid = ttk.Frame(self); mid.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)
        fig = Figure(figsize=(7.5, 5.6), dpi=100)
        self.ax_p1 = fig.add_subplot(221)
        self.ax_p1.set_title("Pressure 1 (mmHg)"); self.ax_p1.set_ylabel("mmHg"); self.ax_p1.grid(True)
        self.ax_p2 = fig.add_subplot(222)
        self.ax_p2.set_title("Pressure 2 (mmHg)"); self.ax_p2.grid(True)
        self.ax_f1 = fig.add_subplot(223, sharex=self.ax_p1)
        self.ax_f1.set_title("Flow 1 (uL/min)"); self.ax_f1.set_xlabel("Time (s)"); self.ax_f1.set_ylabel("uL/min"); self.ax_f1.grid(True)
        self.ax_f2 = fig.add_subplot(224, sharex=self.ax_p1)
        self.ax_f2.set_title("Flow 2 (uL/min)"); self.ax_f2.set_xlabel("Time (s)"); self.ax_f2.grid(True)
        self.fig = fig
        self.canvas = FigureCanvasTkAgg(fig, master=mid)
        self.canvas.get_tk_widget().pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Right column controls
        right = ttk.Frame(mid); right.pack(side=tk.RIGHT, fill=tk.Y, padx=6)

        stepper_frame = ttk.LabelFrame(right, text="Stepper Controls (Arduino)")
        stepper_frame.pack(fill=tk.X, padx=2, pady=4)
        ttk.Button(stepper_frame, text="Pulse", command=lambda: self.send_arduino_single('C')).pack(fill=tk.X, padx=4, pady=2)
        self.btn_forward = ttk.Button(stepper_frame, text="Forward")
        self.btn_forward.pack(fill=tk.X, padx=4, pady=2)
        self.btn_forward.bind('<ButtonPress-1>', lambda e: self.send_arduino_single('F'))
        self.btn_forward.bind('<ButtonRelease-1>', lambda e: self.send_arduino_single('S'))
        self.btn_backward = ttk.Button(stepper_frame, text="Backward")
        self.btn_backward.pack(fill=tk.X, padx=4, pady=2)
        self.btn_backward.bind('<ButtonPress-1>', lambda e: self.send_arduino_single('B'))
        self.btn_backward.bind('<ButtonRelease-1>', lambda e: self.send_arduino_single('S'))
        ttk.Button(stepper_frame, text="Stop", command=lambda: self.send_arduino_single('S')).pack(fill=tk.X, padx=4, pady=2)

        dist_row = ttk.Frame(stepper_frame); dist_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(dist_row, text="Distance:").pack(side=tk.LEFT)
        self.entry_dist = ttk.Entry(dist_row, width=10); self.entry_dist.pack(side=tk.LEFT, padx=4)
        self.entry_dist.bind("<Return>", lambda e: self.send_distance())

        bpm_row = ttk.Frame(stepper_frame); bpm_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(bpm_row, text="BPM:").pack(side=tk.LEFT)
        self.entry_bpm = ttk.Entry(bpm_row, width=10); self.entry_bpm.pack(side=tk.LEFT, padx=4)
        self.entry_bpm.bind("<Return>", lambda e: self.send_bpm())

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
            self.state.arduino_ser = serial.Serial(port, BAUD_ARDUINO, timeout=0.05)
            self.state.t0 = time.time()
            self.clear_buffers()
            self.state.stop_event.clear()
            self.state.worker = SerialWorker(self.state.arduino_ser, self.state.q, self.state.stop_event)
            self.state.worker.start()
            self.log(f"Connected Arduino on {port} @ {BAUD_ARDUINO} baud.")
            self.cfg["arduino_port"] = port; save_config(self.cfg)
        except Exception as e:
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

    def send_arduino_single(self, c: str):
        if not self.require_arduino(): return
        send_single(self.state.arduino_ser, c)

    def send_distance(self):
        if not self.require_arduino(): return
        try: dist = float(self.entry_dist.get().strip())
        except Exception: messagebox.showwarning("Input", "Enter a numeric distance."); return
        send_distance(self.state.arduino_ser, dist)

    def send_bpm(self):
        if not self.require_arduino(): return
        try: bpm = float(self.entry_bpm.get().strip())
        except Exception: messagebox.showwarning("Input", "Enter a numeric BPM."); return
        send_bpm(self.state.arduino_ser, bpm)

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
            path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV","*.csv")])
            if not path: return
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
        self.state.pressure1_t.clear(); self.state.pressure1_v.clear()
        self.state.pressure2_t.clear(); self.state.pressure2_v.clear()
        self.state.flow1_t.clear(); self.state.flow1_v.clear()
        self.state.flow2_t.clear(); self.state.flow2_v.clear()
        self.var_p1.set("— mmHg"); self.var_p2.set("— mmHg")
        self.var_f1.set("— uL/min"); self.var_f2.set("— uL/min"); self.var_temp.set("— °C")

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
        for ax in (self.ax_p1,self.ax_p2,self.ax_f1,self.ax_f2):
            ax.clear(); ax.grid(True)
        self.ax_p1.set_title("Pressure 1 (mmHg)"); self.ax_p1.set_ylabel("mmHg")
        self.ax_p2.set_title("Pressure 2 (mmHg)")
        self.ax_f1.set_title("Flow 1 (uL/min)"); self.ax_f1.set_xlabel("Time (s)"); self.ax_f1.set_ylabel("uL/min")
        self.ax_f2.set_title("Flow 2 (uL/min)"); self.ax_f2.set_xlabel("Time (s)")
        self.canvas.draw_idle()

    def log(self, text: str):
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)

    def drain_queue(self):
        updated = False
        t_now = time.time()
        try:
            while True:
                msg = self.state.q.get_nowait()
                t_rel = msg.get("t", t_now) - self.state.t0
                ts_iso = self._format_bucket_ts(msg.get("t", t_now))
                mtype = msg.get("type")
                val = msg.get("value")

                if mtype == "pressure1":
                    self.state.pressure1_t.append(t_rel); self.state.pressure1_v.append(val)
                    self._trim_window(self.state.pressure1_t, self.state.pressure1_v)
                    self.var_p1.set(f"{val:.2f} mmHg")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "pressure1": f"{val:.6g}"})
                    updated = True

                elif mtype == "pressure2":
                    self.state.pressure2_t.append(t_rel); self.state.pressure2_v.append(val)
                    self._trim_window(self.state.pressure2_t, self.state.pressure2_v)
                    self.var_p2.set(f"{val:.2f} mmHg")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "pressure2": f"{val:.6g}"})
                    updated = True

                elif mtype == "flow1":
                    self.state.flow1_t.append(t_rel); self.state.flow1_v.append(val)
                    self._trim_window(self.state.flow1_t, self.state.flow1_v)
                    display_val = val
                    if self.state.smooth_enabled:
                        display_val = self._avg_tail(list(self.state.flow1_v), self.state.smooth_window)
                    self.var_f1.set(f"{display_val:.2f} uL/min")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "flow1": f"{val:.6g}"})
                    updated = True

                elif mtype == "flow2":
                    self.state.flow2_t.append(t_rel); self.state.flow2_v.append(val)
                    self._trim_window(self.state.flow2_t, self.state.flow2_v)
                    display_val = val
                    if self.state.smooth_enabled:
                        display_val = self._avg_tail(list(self.state.flow2_v), self.state.smooth_window)
                    self.var_f2.set(f"{display_val:.2f} uL/min")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "flow2": f"{val:.6g}"})
                    updated = True

                elif mtype == "temp1":
                    self.var_temp.set(f"{val:.2f} °C")
                    if self.state.recording:
                        self.state.record_q.put({"ts": ts_iso, "tempC": f"{val:.6g}"})

                else:
                    self.log(str(msg.get("value","")))
        except queue.Empty:
            pass

        if updated:
            def series(tdeque, vdeque, do_smooth: bool):
                t = list(tdeque); v = list(vdeque)
                if do_smooth and self.state.smooth_enabled:
                    v = self._smooth(v, self.state.smooth_window)
                return t, v

            self.ax_p1.clear(); self.ax_p1.set_title("Pressure 1 (mmHg)"); self.ax_p1.set_ylabel("mmHg"); self.ax_p1.grid(True)
            t,v = series(self.state.pressure1_t, self.state.pressure1_v, False)
            if t: self.ax_p1.plot(t, v)

            self.ax_p2.clear(); self.ax_p2.set_title("Pressure 2 (mmHg)"); self.ax_p2.grid(True)
            t,v = series(self.state.pressure2_t, self.state.pressure2_v, False)
            if t: self.ax_p2.plot(t, v)

            self.ax_f1.clear(); self.ax_f1.set_title("Flow 1 (uL/min)"); self.ax_f1.set_xlabel("Time (s)"); self.ax_f1.set_ylabel("uL/min"); self.ax_f1.grid(True)
            t,v = series(self.state.flow1_t, self.state.flow1_v, True)
            if t: self.ax_f1.plot(t, v)

            self.ax_f2.clear(); self.ax_f2.set_title("Flow 2 (uL/min)"); self.ax_f2.set_xlabel("Time (s)"); self.ax_f2.grid(True)
            t,v = series(self.state.flow2_t, self.state.flow2_v, True)
            if t: self.ax_f2.plot(t, v)

            self.canvas.draw_idle()

        self.after(50, self.drain_queue)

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

def main():
    app = BioreactorApp()
    app.mainloop()

if __name__ == "__main__":
    main()
