import os, time, queue, threading
from collections import deque
from datetime import datetime
from dataclasses import dataclass, field
from typing import Optional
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

BAUD_ARDUINO = 9600


@dataclass
class State:
    arduino_ser: Optional["serial.Serial"] = None
    pump_ser: Optional["serial.Serial"] = None
    pump: PumpDriver = field(default_factory=PumpDriver)
    t0: float = 0.0
    q: queue.Queue = field(default_factory=queue.Queue)
    stop_event: threading.Event = field(default_factory=threading.Event)
    worker: Optional[SerialWorker] = None

    # Recording state
    recording: bool = False
    record_q: queue.Queue = field(default_factory=queue.Queue)
    record_thread: Optional[threading.Thread] = None
    record_stop: threading.Event = field(default_factory=threading.Event)

    # Bounded in-memory window (~60 s) for plotting
    pressure_t: deque = field(default_factory=lambda: deque())
    pressure_v: deque = field(default_factory=lambda: deque())
    flow_t: deque = field(default_factory=lambda: deque())
    flow_v: deque = field(default_factory=lambda: deque())


class BioreactorApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Thesis Bioreactor (v6)")
        self.geometry("1100x750")
        self.state = State()
        self.cfg = load_config()

        # ------------------- Top: Ports -------------------
        top = ttk.Frame(self)
        top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)

        ttk.Label(top, text="Arduino Port:").grid(row=0, column=0, sticky=tk.W, padx=4)
        self.arduino_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.arduino_combo.grid(row=0, column=1, sticky=tk.W, padx=4)
        self.btn_connect_arduino = ttk.Button(top, text="Connect Arduino", command=self.connect_arduino)
        self.btn_connect_arduino.grid(row=0, column=2, sticky=tk.W, padx=4)
        self.btn_disconnect_arduino = ttk.Button(top, text="Disconnect Arduino", command=self.disconnect_arduino)
        self.btn_disconnect_arduino.grid(row=0, column=3, sticky=tk.W, padx=4)
        self.btn_refresh = ttk.Button(top, text="Refresh Ports", command=self.refresh_ports)
        self.btn_refresh.grid(row=0, column=4, sticky=tk.W, padx=4)

        ttk.Label(top, text="Pump Port:").grid(row=1, column=0, sticky=tk.W, padx=4, pady=(4, 0))
        self.pump_combo = ttk.Combobox(top, state="readonly", width=22, values=[])
        self.pump_combo.grid(row=1, column=1, sticky=tk.W, padx=4, pady=(4, 0))
        self.btn_connect_pump = ttk.Button(top, text="Connect Pump", command=self.connect_pump)
        self.btn_connect_pump.grid(row=1, column=2, sticky=tk.W, padx=4, pady=(4, 0))
        self.btn_disconnect_pump = ttk.Button(top, text="Disconnect Pump", command=self.disconnect_pump)
        self.btn_disconnect_pump.grid(row=1, column=3, sticky=tk.W, padx=4, pady=(4, 0))

        # ------------------- Readouts row -------------------
        readout = ttk.Frame(self)
        readout.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(0, 6))

        self.var_pump_speed = tk.StringVar(value="— rpm")
        self.var_pressure = tk.StringVar(value="— mmHg")
        self.var_flow = tk.StringVar(value="— uL/min")

        ttk.Label(readout, text="Pump speed:").grid(row=0, column=0, sticky=tk.W, padx=(0, 4))
        ttk.Label(readout, textvariable=self.var_pump_speed).grid(row=0, column=1, sticky=tk.W, padx=(0, 12))
        ttk.Label(readout, text="Pressure:").grid(row=0, column=2, sticky=tk.W, padx=(0, 4))
        ttk.Label(readout, textvariable=self.var_pressure).grid(row=0, column=3, sticky=tk.W, padx=(0, 12))
        ttk.Label(readout, text="Flow:").grid(row=0, column=4, sticky=tk.W, padx=(0, 4))
        ttk.Label(readout, textvariable=self.var_flow).grid(row=0, column=5, sticky=tk.W, padx=(0, 12))

        # ------------------- Middle: plots + controls -------------------
        mid = ttk.Frame(self)
        mid.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)

        fig = Figure(figsize=(7, 5), dpi=100)
        self.ax_pressure = fig.add_subplot(211)
        self.ax_pressure.set_title("Pressure (mmHg)")
        self.ax_pressure.set_ylabel("mmHg")
        self.ax_pressure.grid(True)

        self.ax_flow = fig.add_subplot(212, sharex=self.ax_pressure)
        self.ax_flow.set_title("Flow (uL/min)")
        self.ax_flow.set_xlabel("Time (s)")
        self.ax_flow.set_ylabel("uL/min")
        self.ax_flow.grid(True)

        self.fig = fig
        self.canvas = FigureCanvasTkAgg(fig, master=mid)
        self.canvas.get_tk_widget().pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        right = ttk.Frame(mid)
        right.pack(side=tk.RIGHT, fill=tk.Y, padx=6)

        # ------------------- Stepper Controls (Arduino) -------------------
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

        dist_row = ttk.Frame(stepper_frame)
        dist_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(dist_row, text="Distance:").pack(side=tk.LEFT)
        self.entry_dist = ttk.Entry(dist_row, width=10)
        self.entry_dist.pack(side=tk.LEFT, padx=4)
        self.entry_dist.bind("<Return>", lambda e: self.send_distance())

        bpm_row = ttk.Frame(stepper_frame)
        bpm_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(bpm_row, text="BPM:").pack(side=tk.LEFT)
        self.entry_bpm = ttk.Entry(bpm_row, width=10)
        self.entry_bpm.pack(side=tk.LEFT, padx=4)
        self.entry_bpm.bind("<Return>", lambda e: self.send_bpm())

        # ------------------- Pump Controls -------------------
        pump_frame = ttk.LabelFrame(right, text="Pump Controls")
        pump_frame.pack(fill=tk.X, padx=2, pady=4)

        self.pump_direction_cw = True
        self.pump_running = False
        
        self.btn_pump_toggle = ttk.Button(pump_frame, text="Start", command=self.toggle_pump)
        self.btn_pump_toggle.pack(fill=tk.X, padx=4, pady=2)
                
        def _toggle_dir():
            self.pump_direction_cw = not self.pump_direction_cw
            self.btn_pump_dir.configure(
                text=("Direction: Clockwise" if self.pump_direction_cw else "Direction: Counter-Clockwise")
            )

        self.btn_pump_dir = ttk.Button(pump_frame, text="Direction: Clockwise", command=_toggle_dir)
        self.btn_pump_dir.pack(fill=tk.X, padx=4, pady=2)

        def _pump_start():
            if self.pump_direction_cw:
                self.state.pump.start_forward()
                self.log("Pump command: X81C+")
            else:
                self.state.pump.start_reverse()
                self.log("Pump command: X81C-")
                
        
        rpm_row = ttk.Frame(pump_frame)
        rpm_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(rpm_row, text="RPM:").pack(side=tk.LEFT)
        self.entry_rpm = ttk.Entry(rpm_row, width=10)
        self.entry_rpm.pack(side=tk.LEFT, padx=4)
        self.entry_rpm.bind("<Return>", lambda e: self.set_pump_rpm())

               
        # ------------------- Actions + Log -------------------
        actions = ttk.LabelFrame(right, text="Actions")
        actions.pack(fill=tk.X, padx=2, pady=4)
        self.btn_record = ttk.Button(actions, text="Start Recording", command=self.toggle_recording)
        self.btn_record.pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(actions, text="Reset Plots", command=self.reset_plots).pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(actions, text="Clear Log", command=lambda: self.log_text.delete('1.0', tk.END)).pack(fill=tk.X, padx=4, pady=2)

        log_frame = ttk.LabelFrame(right, text="Log")
        log_frame.pack(fill=tk.BOTH, expand=True, padx=2, pady=4)
        self.log_text = tk.Text(log_frame, width=40, height=15, wrap="word")
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        # Init
        self.refresh_ports()
        self.after(50, self.drain_queue)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------- Ports -------------------
    def refresh_ports(self):
        ports = list_serial_ports()
        values = [p.device for p in ports]
        self.arduino_combo["values"] = values
        self.pump_combo["values"] = values

        ard_saved = self.cfg.get("arduino_port")
        pump_saved = self.cfg.get("pump_port")

        if ard_saved in values:
            self.arduino_combo.set(ard_saved)
        elif values:
            self.arduino_combo.current(0)

        if pump_saved in values:
            self.pump_combo.set(pump_saved)
        elif values:
            self.pump_combo.current(0)

    def connect_arduino(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial")
            return
        port = self.arduino_combo.get().strip()
        if not port:
            messagebox.showwarning("Select Port", "Please select an Arduino COM port.")
            return
        try:
            self.state.arduino_ser = serial.Serial(port, BAUD_ARDUINO, timeout=0.05)
            self.state.t0 = time.time()
            self.state.pressure_t.clear(); self.state.pressure_v.clear()
            self.state.flow_t.clear(); self.state.flow_v.clear()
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
            if self.state.worker and self.state.worker.is_alive():
                self.state.worker.join(timeout=1.0)
        except Exception:
            pass
        try:
            if self.state.arduino_ser and self.state.arduino_ser.is_open:
                self.state.arduino_ser.close()
        except Exception:
            pass
        self.state.worker = None
        self.log("Disconnected Arduino.")

    def connect_pump(self):
        if serial is None:
            messagebox.showerror("Error", "pyserial not installed. Run: pip install pyserial")
            return
        port = self.pump_combo.get().strip()
        if not port:
            messagebox.showwarning("Select Port", "Please select a Pump COM port.")
            return
        try:
            self.state.pump_ser = serial.Serial(port, BAUD_ARDUINO, timeout=0.05)
            self.state.pump.attach(self.state.pump_ser)
            self.pump_running = False
            self.btn_pump_toggle.configure(text="Start") 
            self.var_pump_speed.set("— rpm")
            self.log(f"Connected Pump on {port}.")
            self.cfg["pump_port"] = port; save_config(self.cfg)
        except Exception as e:
            messagebox.showerror("Connection Error", str(e))

    def disconnect_pump(self):
        try:
            if self.state.pump_ser and self.state.pump_ser.is_open:
                self.state.pump_ser.close()
        except Exception:
            pass
        self.state.pump.attach(None)
        self.var_pump_speed.set("— rpm")
        self.pump_running = False
        self.btn_pump_toggle.configure(text="Start")
        self.log("Disconnected Pump.")

    # ------------------- Arduino commands -------------------
    def require_arduino(self) -> bool:
        if not (self.state.arduino_ser and self.state.arduino_ser.is_open):
            messagebox.showwarning("Arduino", "Arduino is not connected.")
            return False
        return True

    def send_arduino_single(self, c: str):
        if not self.require_arduino():
            return
        send_single(self.state.arduino_ser, c)

    def send_distance(self):
        if not self.require_arduino():
            return
        try:
            dist = float(self.entry_dist.get().strip())
        except Exception:
            messagebox.showwarning("Input", "Enter a numeric distance.")
            return
        send_distance(self.state.arduino_ser, dist)

    def send_bpm(self):
        if not self.require_arduino():
            return
        try:
            bpm = float(self.entry_bpm.get().strip())
        except Exception:
            messagebox.showwarning("Input", "Enter a numeric BPM.")
            return
        send_bpm(self.state.arduino_ser, bpm)

    # ------------------- Pump RPM logic -------------------
    def set_pump_rpm(self):
        if not self.state.pump.is_ready():
            messagebox.showwarning("Pump", "Pump is not connected.")
            return
        try:
            rpm = float(self.entry_rpm.get().strip())
        except Exception:
            messagebox.showwarning("Input", "Enter numeric RPM.")
            return

        clamped = max(0.0, min(150.0, rpm))
        if clamped != rpm:
            self.log(f"RPM out of range; clamped to {clamped:.2f} rpm (limits: 0–150 rpm)")
            rpm = clamped

        steps = int(rpm * (3200.0 / 60.0))  # RPM -> steps/s
        self.state.pump.set_steps(steps)
        try:
            self.var_pump_speed.set(f"{rpm:.2f} rpm")
        except Exception:
            pass
        self.log(f"Pump command: X81E{steps} (from {rpm:.2f} rpm)")
        
    def toggle_pump(self):
        """Start or Stop the pump based on current state."""
        if not self.state.pump.is_ready():
            messagebox.showwarning("Pump", "Pump is not connected.")
            return
 
    # ------------------- Pump on/off toggle -------------------
        if not self.pump_running:
            # Start
            if self.pump_direction_cw:
                self.state.pump.start_forward()
                self.log("Pump command: X81C+")
            else:
                self.state.pump.start_reverse()
                self.log("Pump command: X81C-")
            self.pump_running = True
            try:
                self.btn_pump_toggle.configure(text="Stop")
            except Exception:
                pass
        else:
            # Stop
            self.state.pump.stop()
            self.log("Pump command: X81!")
            self.pump_running = False
            try:
                self.btn_pump_toggle.configure(text="Start")
            except Exception:
                pass

    # ------------------- Recording toggle -------------------
    def toggle_recording(self):
        if not self.state.recording:
            path = filedialog.asksaveasfilename(
                defaultextension=".csv", filetypes=[("CSV", "*.csv")]
            )
            if not path:
                return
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
            except Exception:
                pass
            self.state.record_thread = None
            self.state.recording = False
            self.btn_record.configure(text="Start Recording")
            self.log("Recording stopped.")

    # ------------------- Plot / Log -------------------
    def reset_plots(self):
        self.state.t0 = time.time()
        self.state.pressure_t.clear(); self.state.pressure_v.clear()
        self.state.flow_t.clear(); self.state.flow_v.clear()

        self.ax_pressure.clear()
        self.ax_pressure.set_title("Pressure (mmHg)")
        self.ax_pressure.set_ylabel("mmHg")
        self.ax_pressure.grid(True)

        self.ax_flow.clear()
        self.ax_flow.set_title("Flow (uL/min)")
        self.ax_flow.set_xlabel("Time (s)")
        self.ax_flow.set_ylabel("uL/min")
        self.ax_flow.grid(True)

        self.var_pressure.set("— mmHg")
        self.var_flow.set("— uL/min")
        self.canvas.draw_idle()

    def log(self, text: str):
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)

    def drain_queue(self):
        try:
            updated = False
            t_now = time.time()
            while True:
                msg = self.state.q.get_nowait()
                t_rel = msg.get("t", t_now) - self.state.t0
                ts_iso = datetime.fromtimestamp(msg.get("t", t_now)).isoformat(timespec="seconds")

                if msg["type"] == "pressure":
                    self.state.pressure_t.append(t_rel)
                    self.state.pressure_v.append(msg["value"])
                    tmax = self.state.pressure_t[-1]
                    while self.state.pressure_t and (tmax - self.state.pressure_t[0] > 60.0):
                        self.state.pressure_t.popleft(); self.state.pressure_v.popleft()
                    try:
                        self.var_pressure.set(f"{msg['value']:.2f} mmHg")
                    except Exception:
                        pass
                    if self.state.recording:
                        self.state.record_q.put([ts_iso, f"{msg['value']:.6g}", ""])
                    updated = True

                elif msg["type"] == "flow":
                    self.state.flow_t.append(t_rel)
                    self.state.flow_v.append(msg["value"])
                    tmax = self.state.flow_t[-1]
                    while self.state.flow_t and (tmax - self.state.flow_t[0] > 60.0):
                        self.state.flow_t.popleft(); self.state.flow_v.popleft()
                    try:
                        self.var_flow.set(f"{msg['value']:.2f} uL/min")
                    except Exception:
                        pass
                    if self.state.recording:
                        self.state.record_q.put([ts_iso, "", f"{msg['value']:.6g}"])
                    updated = True

                else:
                    self.log(str(msg.get("value", "")))
        except queue.Empty:
            pass

        if updated:
            self.ax_pressure.clear()
            self.ax_pressure.set_title("Pressure (mmHg)")
            self.ax_pressure.set_ylabel("mmHg")
            self.ax_pressure.grid(True)
            if self.state.pressure_t:
                self.ax_pressure.plot(list(self.state.pressure_t), list(self.state.pressure_v))

            self.ax_flow.clear()
            self.ax_flow.set_title("Flow (uL/min)")
            self.ax_flow.set_xlabel("Time (s)")
            self.ax_flow.set_ylabel("uL/min")
            self.ax_flow.grid(True)
            if self.state.flow_t:
                self.ax_flow.plot(list(self.state.flow_t), list(self.state.flow_v))

            self.canvas.draw_idle()

        self.after(50, self.drain_queue)

    # ------------------- Shutdown -------------------
    def on_close(self):
        # Stop recording if active
        try:
            if self.state.recording:
                self.state.record_stop.set()
                if self.state.record_thread and self.state.record_thread.is_alive():
                    self.state.record_thread.join(timeout=2.0)
        except Exception:
            pass
        # Disconnect devices
        try:
            self.disconnect_arduino()
        except Exception:
            pass
        try:
            self.disconnect_pump()
        except Exception:
            pass
        self.destroy()


def main():
    app = BioreactorApp()
    app.mainloop()


if __name__ == "__main__":
    main()
