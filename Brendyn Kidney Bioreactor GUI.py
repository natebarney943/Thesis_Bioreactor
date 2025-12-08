import sys
import math
import time
import serial
import serial.tools.list_ports
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QLabel, QPlainTextEdit, QComboBox, QPushButton,
    QGroupBox, QGridLayout, QSpacerItem, QSizePolicy, QSpinBox
)
from PyQt6.QtCore import Qt, QSize, QObject, QThread, pyqtSignal, QTimer
from PyQt6.QtGui import QPixmap
from PyQt6.QtWidgets import QSplashScreen
from datetime import datetime
import pyqtgraph as pg
import os
import csv
import re
from collections import deque

# -------------------------- Plot Helpers --------------------------
class CleanAxis(pg.AxisItem):
    def tickStrings(self, values, scale, spacing):
        out = []
        for v in values:
            out.append(str(int(v)) if abs(v - int(v)) < 1e-6 else f"{v:.2f}")
        return out

def make_clean_plot(*, y_label=("Value", ""), x_label=("Time", "s")) -> pg.PlotWidget:
    pw = pg.PlotWidget(axisItems={
        "bottom": CleanAxis(orientation="bottom"),
        "left": CleanAxis(orientation="left")
    })
    pw.setBackground("w")
    pw.showGrid(x=True, y=True)
    pw.setLabel("left", *y_label)
    pw.setLabel("bottom", *x_label)
    return pw

# -------------------------- LED Widget ----------------------------
class StatusLED(QLabel):
    def __init__(self):
        super().__init__()
        self.setFixedSize(15, 15)
        self.setStyleSheet("background-color: grey; border-radius: 7px;")
        self.flash_timer = QTimer(self)
        self.flash_timer.timeout.connect(self.toggle_flash)
        self._flashing = False
        self._flash_state = False

    def set_color(self, color):
        self.flash_timer.stop()
        self._flashing = False
        self.setStyleSheet(f"background-color: {color}; border-radius: 7px;")

    def start_flashing_red(self):
        self._flashing = True
        self._flash_state = False
        self.flash_timer.start(500)

    def toggle_flash(self):
        if not self._flashing:
            return
        self._flash_state = not self._flash_state
        color = "red" if self._flash_state else "grey"
        self.setStyleSheet(f"background-color: {color}; border-radius: 7px;")

# -------------------------- Serial Worker (Pump) -------------------
class SerialWorker(QObject):
    response_received = pyqtSignal(str)
    error_occurred = pyqtSignal(str)
    connection_status = pyqtSignal(bool)

    def __init__(self, port: str = "", baudrate: int = 9600,
                 retry_attempts: int = 5, backoff_initial: float = 0.2, backoff_factor: float = 2.0):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.retry_attempts = retry_attempts
        self.backoff_initial = backoff_initial
        self.backoff_factor = backoff_factor

    def run_connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.connection_status.emit(True)
        except serial.SerialException as e:
            self.error_occurred.emit(f"Failed to connect to {self.port}: {e}")
            self.connection_status.emit(False)

    def run_disconnect(self):
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.connection_status.emit(False)

    def send_command(self, command: str):
        """Send command with CR; read CR-terminated response; retry on transient errors."""
        if not self.ser or not self.ser.is_open:
            self.error_occurred.emit("Error: Not connected to a serial port.")
            return

        full_command = (command + '\r').encode('ascii', errors='ignore')
        tries = self.retry_attempts + 1
        for attempt in range(tries):
            try:
                written = self.ser.write(full_command)
                if written != len(full_command):
                    raise serial.SerialTimeoutException(f"Short write ({written}/{len(full_command)} bytes)")
                response = self.ser.read_until(b'\r').decode('ascii', errors='ignore').strip()
                self.response_received.emit(response)
                return
            except (serial.SerialTimeoutException, serial.SerialException) as e:
                if attempt < self.retry_attempts:
                    delay = self.backoff_initial * (self.backoff_factor ** attempt)
                    self.error_occurred.emit(
                        f"Serial I/O failure on '{command}': {e}. Retrying in {delay:.1f}s "
                        f"[{attempt+1}/{self.retry_attempts}]"
                    )
                    time.sleep(delay)
                    continue
                else:
                    self.error_occurred.emit(f"Serial communication error after retries on '{command}': {e}")
                    self.run_disconnect()
                    return
            except Exception as e:
                self.error_occurred.emit(f"Unexpected serial error on '{command}': {e}")
                self.run_disconnect()
                return

# -------------------------- Sensor Worker (Arduino) ----------------
class SensorWorker(QObject):
    sensor_data = pyqtSignal(float, float, float, float)  # P, F, pH, O2
    error_occurred = pyqtSignal(str)
    connection_status = pyqtSignal(bool)

    def __init__(self, port: str = "", baudrate: int = 9600):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self._poll_timer = None  # created in run_connect

    def run_connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self.connection_status.emit(True)

            self._poll_timer = QTimer(self)
            self._poll_timer.setInterval(50)  # 20 Hz read
            self._poll_timer.timeout.connect(self._read_once)
            self._poll_timer.start()
        except serial.SerialException as e:
            self.error_occurred.emit(f"Sensor connect failed on {self.port}: {e}")
            self.connection_status.emit(False)

    def run_disconnect(self):
        if self._poll_timer is not None:
            try:
                self._poll_timer.stop()
                self._poll_timer.deleteLater()
            except Exception:
                pass
            self._poll_timer = None

        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.connection_status.emit(False)

    def _read_once(self):
        if not self.ser or not self.ser.is_open:
            return
        try:
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                return

            # Expect: P:xx,F:yy,pH:zz,O2:aa (case-sensitive pH / O2 supported)
            p = re.search(r"[Pp]\s*:\s*([-+]?\d*\.?\d+)", line)
            f = re.search(r"[Ff]\s*:\s*([-+]?\d*\.?\d+)", line)
            ph = re.search(r"(?:pH)\s*:\s*([-+]?\d*\.?\d+)", line)
            o2 = re.search(r"(?:O2)\s*:\s*([-+]?\d*\.?\d+)", line)
            if all([p, f, ph, o2]):
                P = float(p.group(1))
                F = float(f.group(1))
                PH = float(ph.group(1))
                O2 = float(o2.group(1))
                self.sensor_data.emit(P, F, PH, O2)
                return

            # CSV fallback: P,F,pH,O2
            parts = [s.strip() for s in line.split(",")]
            if len(parts) >= 4:
                P = float(parts[0]); F = float(parts[1])
                PH = float(parts[2]); O2 = float(parts[3])
                self.sensor_data.emit(P, F, PH, O2)
                return
        except Exception as e:
            self.error_occurred.emit(f"Sensor read error: {e}")
            
    def send_command(self, command: str):
        """Send command with CR; read CR-terminated response; retry on transient errors."""
        if not self.ser or not self.ser.is_open:
            self.error_occurred.emit("Error: Not connected to a serial port.")
            return

        full_command = (command + '\r').encode('ascii', errors='ignore')
        tries = self.retry_attempts + 1
        for attempt in range(tries):
            try:
                written = self.ser.write(full_command)
                if written != len(full_command):
                    raise serial.SerialTimeoutException(f"Short write ({written}/{len(full_command)} bytes)")
                response = self.ser.read_until(b'\r').decode('ascii', errors='ignore').strip()
                self.response_received.emit(response)
                return
            except (serial.SerialTimeoutException, serial.SerialException) as e:
                if attempt < self.retry_attempts:
                    delay = self.backoff_initial * (self.backoff_factor ** attempt)
                    self.error_occurred.emit(
                        f"Serial I/O failure on '{command}': {e}. Retrying in {delay:.1f}s "
                        f"[{attempt+1}/{self.retry_attempts}]"
                    )
                    time.sleep(delay)
                    continue
                else:
                    self.error_occurred.emit(f"Serial communication error after retries on '{command}': {e}")
                    self.run_disconnect()
                    return
            except Exception as e:
                self.error_occurred.emit(f"Unexpected serial error on '{command}': {e}")
                self.run_disconnect()
                return

# -------------------------- Protocol Worker -----------------------
class ProtocolWorker(QObject):
    log_signal = pyqtSignal(str)
    send_command_signal = pyqtSignal(str)
    update_speed_signal = pyqtSignal(int)   # signed speed for readout
    finished = pyqtSignal()
    protocol_started = pyqtSignal()
    protocol_stopped = pyqtSignal()
    protocol_paused  = pyqtSignal()
    protocol_resumed = pyqtSignal()

    def __init__(self):
        super().__init__()
        # parameters
        self.fill_speed = 1000
        self.fill_time  = 60
        self.fill_max_pressure = 10.0
        self.hold1_time = 10
        self.void_speed = 1000
        self.void_time  = 60
        self.hold2_time = 10
        self.void_min_pressure = 0.0

        # runtime
        self.running = False
        self.paused = False
        self.current_phase = None
        self._phase_timer = QTimer()
        self._phase_timer.setSingleShot(True)
        self._phase_timer_active_cb = None
        self._phase_started_at = None
        self._phase_remaining_ms = 0

    # ---- Public controls ----
    def start_protocol(self):
        if self.running:
            return
        self.running = True
        self.paused = False
        self.protocol_started.emit()
        self._run_fill_phase()

    def stop_protocol(self):
        if not self.running:
            return
        self.running = False
        self.paused = False
        self._stop_timer()
        self.send_command_signal.emit("X81!")
        self.update_speed_signal.emit(0)
        self.log_signal.emit("Protocol stopped by user.")
        self.finished.emit()
        self.protocol_stopped.emit()

    def pause_protocol(self):
        if not self.running or self.paused:
            return
        self.paused = True
        if self._phase_started_at is not None:
            elapsed_ms = int((datetime.now() - self._phase_started_at).total_seconds() * 1000)
        else:
            elapsed_ms = 0
        self._phase_remaining_ms = max(0, self._phase_remaining_ms - elapsed_ms)
        self._stop_timer()
        self.send_command_signal.emit("X81!")
        self.update_speed_signal.emit(0)
        self.log_signal.emit(f"Protocol paused (phase={self.current_phase}, remaining={self._phase_remaining_ms/1000:.2f}s).")
        self.protocol_paused.emit()

    def resume_protocol(self):
        if not self.running or not self.paused:
            return
        self.paused = False
        if self.current_phase == "fill":
            self.send_command_signal.emit(f"X81E{self.fill_speed}")
            self.update_speed_signal.emit(self.fill_speed)
            self.send_command_signal.emit("X81C+")
            self.send_command_signal.emit("X81R")
            self._arm_ms(self._phase_remaining_ms, self._run_hold1_phase)
        elif self.current_phase == "hold1":
            self.send_command_signal.emit("X81!")
            self.update_speed_signal.emit(0)
            self._arm_ms(self._phase_remaining_ms, self._run_void_phase)
        elif self.current_phase == "void":
            self.send_command_signal.emit(f"X81E{self.void_speed}")
            self.update_speed_signal.emit(-self.void_speed)
            self.send_command_signal.emit("X81C-")
            self.send_command_signal.emit("X81R")
            self._arm_ms(self._phase_remaining_ms, self._run_hold2_phase)
        elif self.current_phase == "hold2":
            self.send_command_signal.emit("X81!")
            self.update_speed_signal.emit(0)
            self._arm_ms(self._phase_remaining_ms, self._run_fill_phase)

        self.log_signal.emit(f"Protocol resumed (phase={self.current_phase}, remaining={self._phase_remaining_ms/1000:.2f}s).")
        self.protocol_resumed.emit()

    # ---- Internal helpers ----
    def _stop_timer(self):
        try:
            if self._phase_timer.isActive():
                self._phase_timer.stop()
        except Exception:
            pass
        try:
            if self._phase_timer_active_cb is not None:
                self._phase_timer.timeout.disconnect(self._phase_timer_active_cb)
        except Exception:
            pass
        self._phase_timer_active_cb = None

    def _arm_ms(self, ms: int, next_cb):
        self._stop_timer()
        self._phase_timer_active_cb = next_cb
        self._phase_timer.timeout.connect(next_cb)
        self._phase_started_at = datetime.now()
        self._phase_remaining_ms = max(0, int(ms))
        self._phase_timer.start(self._phase_remaining_ms)

    def _arm_s(self, seconds: int, next_cb):
        self._arm_ms(int(seconds) * 1000, next_cb)

    # ---- Phases ----
    def _run_fill_phase(self):
        if not self.running or self.paused:
            return
        self.current_phase = "fill"
        self.log_signal.emit(f"Protocol: Running CW for {self.fill_time}s @ {self.fill_speed} steps/sec")
        self.send_command_signal.emit(f"X81E{self.fill_speed}")
        self.update_speed_signal.emit(self.fill_speed)
        self.send_command_signal.emit("X81C+")
        self.send_command_signal.emit("X81R")
        self._arm_s(self.fill_time, self._run_hold1_phase)

    def _run_hold1_phase(self):
        if not self.running or self.paused:
            return
        self.current_phase = "hold1"
        self.log_signal.emit(f"Protocol: Hold (stopped) for {self.hold1_time}s")
        self.send_command_signal.emit("X81!")
        self.update_speed_signal.emit(0)
        self._arm_s(self.hold1_time, self._run_void_phase)

    def _run_void_phase(self):
        if not self.running or self.paused:
            return
        self.current_phase = "void"
        self.log_signal.emit(f"Protocol: Running CCW for {self.void_time}s @ {self.void_speed} steps/sec")
        self.send_command_signal.emit(f"X81E{self.void_speed}")
        self.update_speed_signal.emit(-self.void_speed)
        self.send_command_signal.emit("X81C-")
        self.send_command_signal.emit("X81R")
        self._arm_s(self.void_time, self._run_hold2_phase)

    def _run_hold2_phase(self):
        if not self.running or self.paused:
            return
        self.current_phase = "hold2"
        self.log_signal.emit(f"Protocol: Hold (stopped) for {self.hold2_time}s")
        self.send_command_signal.emit("X81!")
        self.update_speed_signal.emit(0)
        self._arm_s(self.hold2_time, self._run_fill_phase)

    def on_sensor_sample(self, pressure: float, flow: float, ph: float, oxygen: float):
        """Pressure cutoff safety during fill (and optional during void)."""
        if not self.running or self.paused:
            return
        if self.current_phase == "fill":
            if pressure >= self.fill_max_pressure:
                self._stop_timer()
                self.log_signal.emit(
                    f"Pressure cutoff reached → P={pressure:.2f} mmHg (limit {self.fill_max_pressure:.2f}). Advancing to Hold 1."
                )
                self.send_command_signal.emit("X81!")
                self.update_speed_signal.emit(0)
                self._run_hold1_phase()
                return
        if self.current_phase == "void":
            if pressure <= self.void_min_pressure:
                self._stop_timer()
                self.log_signal.emit(
                    f"Low pressure reached → P={pressure:.2f} mmHg (limit {self.void_min_pressure:.2f}). Advancing to Hold 2."
                )
                self.send_command_signal.emit("X81!")
                self.update_speed_signal.emit(0)
                self._run_hold2_phase()
                return

# -------------------------- Main Application ----------------------
class BioreactorApp(QMainWindow):
    connect_signal = pyqtSignal()
    disconnect_signal = pyqtSignal()
    send_command_signal = pyqtSignal(str)

    def __init__(self, progress_cb=None):
        super().__init__()
        self.setWindowTitle("Bioreactor Pump Controller")

        # State
        self.pump_direction = "CW"
        self.is_connected = False
        self.sensor_connected = False
        self.is_pump_running = False
        self._last_command = ""
        self._accept_sensor_updates = False

        # For CSV/log rollover
        os.makedirs("data", exist_ok=True)
        timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self._current_log_day = datetime.now().strftime("%Y-%m-%d")
        self.log_filename = os.path.join("data", f"bioreactor_log_{timestamp}.txt")
        self.csv_filename = self.log_filename.replace(".txt", ".csv")

        # Sensor auto-reconnect
        self._sensor_connecting = False
        self._sensor_last_good_port = None
        self._sensor_reconnect_timer = QTimer(self)
        self._sensor_reconnect_timer.setSingleShot(True)
        self._sensor_reconnect_timer.timeout.connect(self._try_sensor_reconnect)
        self._sensor_reconnect_base_sec = 3.0
        self._sensor_reconnect_max_sec  = 30.0
        self._sensor_reconnect_delay_sec = self._sensor_reconnect_base_sec
        self._sensor_user_stop = False

        # UI
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # Font
        font = self.font()
        font.setPointSize(10)
        self.setFont(font)

        # ---------------- Status Log ----------------
        status_log_box = QGroupBox("Status Log")
        status_log_layout = QVBoxLayout()
        self.status_log = QPlainTextEdit()
        self.status_log.setReadOnly(True)
        status_log_layout.addWidget(self.status_log)
        status_log_box.setLayout(status_log_layout)
        main_layout.addWidget(status_log_box, 2)
        self.status_log.appendPlainText(f"[INFO] Status log data saving to: {self.log_filename}")

        # ---------------- Serial Connections ----------------
        serial_box = QGroupBox("Serial Connections")
        serial_v = QVBoxLayout()

        # Pump row
        pump_row = QHBoxLayout()
        pump_row.addWidget(QLabel("Motor COM Port:"))
        self.pump_port_selector = QComboBox()
        self.refresh_ports_button = QPushButton("Refresh")
        self.connect_button = QPushButton("Connect")
        self.disconnect_button = QPushButton("Disconnect")
        self.connection_led = StatusLED()
        pump_row.addWidget(self.pump_port_selector, 1)
        pump_row.addWidget(self.refresh_ports_button)
        pump_row.addWidget(self.connect_button)
        pump_row.addWidget(self.disconnect_button)
        pump_row.addWidget(self.connection_led)

        # Sensor row
        sensor_row = QHBoxLayout()
        sensor_row.addWidget(QLabel("Arduino COM Port:"))
        self.sensor_port_selector = QComboBox()
        self.sensor_refresh_button = QPushButton("Refresh")
        self.sensor_connect_button = QPushButton("Connect")
        self.sensor_disconnect_button = QPushButton("Disconnect")
        self.sensor_led = StatusLED()
        sensor_row.addWidget(self.sensor_port_selector, 1)
        sensor_row.addWidget(self.sensor_refresh_button)
        sensor_row.addWidget(self.sensor_connect_button)
        sensor_row.addWidget(self.sensor_disconnect_button)
        sensor_row.addWidget(self.sensor_led)

        self.sensor_port_selector.currentTextChanged.connect(lambda _: self._reset_sensor_reconnect_backoff())

        serial_v.addLayout(pump_row)
        serial_v.addLayout(sensor_row)
        serial_box.setLayout(serial_v)
        main_layout.addWidget(serial_box)

        self.refresh_ports()
        self.refresh_sensor_ports()
        self.sensor_led.set_color("red")
        self.update_sensor_ui_state()

        # ---------------- Manual Pump Controls ----------------
        pump_group = QGroupBox("Pump Controls")
        pump_layout = QGridLayout()

        pump_layout.addWidget(QLabel("Speed (steps/sec):"), 0, 0)
        self.speed_input = QSpinBox()
        self.speed_input.setRange(0, 3200)
        self.speed_input.setValue(1000)
        pump_layout.addWidget(self.speed_input, 0, 1)

        self.set_speed_button = QPushButton("Set Speed")
        pump_layout.addWidget(self.set_speed_button, 0, 2)

        # Direction / Start / Stop
        self.direction_button = QPushButton("Direction: Clockwise")
        self.start_pump_button = QPushButton("Start Pump")
        self.stop_pump_button = QPushButton("Stop Pump")
        pump_layout.addWidget(self.direction_button, 0, 3)

        # Make start fill left half and stop fill right half of row 1
        pump_layout.addWidget(self.start_pump_button, 1, 0, 1, 2)
        pump_layout.addWidget(self.stop_pump_button, 1, 2, 1, 2)

        pump_group.setLayout(pump_layout)
        main_layout.addWidget(pump_group)

        # ---------------- Stepper Motor Controls ----------------
        stepper_group = QGroupBox("Stepper Motor Controls")
        stepper_layout = QHBoxLayout()
        self.stepper_forward_button = QPushButton("Forward")
        self.stepper_reverse_button = QPushButton("Reverse")
        stepper_layout.addWidget(self.stepper_reverse_button)
        stepper_layout.addWidget(self.stepper_forward_button)
        stepper_group.setLayout(stepper_layout)
        main_layout.addWidget(stepper_group)

        # ---------------- Protocol Controls ----------------
        protocol_box = QGroupBox("Protocol Controls")
        protocol_layout = QVBoxLayout()

        controls_row = QHBoxLayout()
        # Fill
        fill_group = QGroupBox("Fill")
        fill_v = QVBoxLayout()
        fr1 = QHBoxLayout(); fr2 = QHBoxLayout(); fr3 = QHBoxLayout()
        fr1.addWidget(QLabel("Speed (steps/sec):"))
        self.fill_speed_spin = QSpinBox(); self.fill_speed_spin.setRange(0, 3200); self.fill_speed_spin.setValue(1000)
        fr1.addWidget(self.fill_speed_spin)
        fr2.addWidget(QLabel("Duration (sec):"))
        self.fill_duration_spin = QSpinBox(); self.fill_duration_spin.setRange(1, 3600); self.fill_duration_spin.setValue(60)
        fr2.addWidget(self.fill_duration_spin)
        fr3.addWidget(QLabel("Max Pressure (mmHg):"))
        self.fill_max_pressure_spin = QSpinBox(); self.fill_max_pressure_spin.setRange(0, 300); self.fill_max_pressure_spin.setValue(10)
        fr3.addWidget(self.fill_max_pressure_spin)
        fill_v.addLayout(fr1); fill_v.addLayout(fr2); fill_v.addLayout(fr3)
        fill_group.setLayout(fill_v)
        controls_row.addWidget(fill_group)

        # Hold 1
        hold1_group = QGroupBox("Hold 1")
        hold1_v = QVBoxLayout()
        h1r = QHBoxLayout()
        h1r.addWidget(QLabel("Duration (sec):"))
        self.hold1_duration_spin = QSpinBox(); self.hold1_duration_spin.setRange(1, 3600); self.hold1_duration_spin.setValue(10)
        h1r.addWidget(self.hold1_duration_spin)
        hold1_v.addLayout(h1r)
        hold1_group.setLayout(hold1_v)
        controls_row.addWidget(hold1_group)

        # Void
        void_group = QGroupBox("Void")
        void_v = QVBoxLayout()
        vr1 = QHBoxLayout(); vr2 = QHBoxLayout(); vr3 = QHBoxLayout()
        vr1.addWidget(QLabel("Speed (steps/sec):"))
        self.void_speed_spin = QSpinBox(); self.void_speed_spin.setRange(0, 3200); self.void_speed_spin.setValue(1000)
        vr1.addWidget(self.void_speed_spin)
        vr2.addWidget(QLabel("Duration (sec):"))
        self.void_duration_spin = QSpinBox(); self.void_duration_spin.setRange(1, 3600); self.void_duration_spin.setValue(60)
        vr2.addWidget(self.void_duration_spin)
        vr3.addWidget(QLabel("Min Pressure (mmHg):"))
        self.void_min_pressure_spin = QSpinBox(); self.void_min_pressure_spin.setRange(0, 300); self.void_min_pressure_spin.setValue(0)
        vr3.addWidget(self.void_min_pressure_spin)
        void_v.addLayout(vr1); void_v.addLayout(vr2); void_v.addLayout(vr3)
        void_group.setLayout(void_v)
        controls_row.addWidget(void_group)

        # Hold 2
        hold2_group = QGroupBox("Hold 2")
        hold2_v = QVBoxLayout()
        h2r = QHBoxLayout()
        h2r.addWidget(QLabel("Duration (sec):"))
        self.hold2_duration_spin = QSpinBox(); self.hold2_duration_spin.setRange(1, 3600); self.hold2_duration_spin.setValue(10)
        h2r.addWidget(self.hold2_duration_spin)
        hold2_v.addLayout(h2r)
        hold2_group.setLayout(hold2_v)
        controls_row.addWidget(hold2_group)

        protocol_layout.addLayout(controls_row)

        # Start / Pause / Stop
        btn_row = QHBoxLayout()
        self.start_protocol_button = QPushButton("Start Protocol")
        self.pause_protocol_button = QPushButton("Pause Protocol")
        self.stop_protocol_button = QPushButton("Stop Protocol")
        self.pause_protocol_button.setEnabled(False)
        self.stop_protocol_button.setEnabled(False)
        btn_row.addWidget(self.start_protocol_button)
        btn_row.addWidget(self.pause_protocol_button)
        btn_row.addWidget(self.stop_protocol_button)
        protocol_layout.addLayout(btn_row)

        protocol_box.setLayout(protocol_layout)
        main_layout.addWidget(protocol_box)

        # ---------------- Numerical Readout ----------------
        readout_box = QGroupBox("Numerical Readout")
        readout_layout = QHBoxLayout()

        # Motor speed first
        motor_col = QVBoxLayout()
        motor_col.addWidget(QLabel("Motor Speed (steps/sec):"))
        self.motor_speed_value = QLabel("0")
        self.motor_speed_value.setStyleSheet("font-weight: bold; font-size: 14pt;")
        motor_col.addWidget(self.motor_speed_value)
        readout_layout.addLayout(motor_col)

        p_col = QVBoxLayout()
        p_col.addWidget(QLabel("Pressure (mmHg):"))
        self.pressure_value = QLabel("—")
        self.pressure_value.setStyleSheet("font-weight: bold; font-size: 14pt;")
        p_col.addWidget(self.pressure_value)
        readout_layout.addLayout(p_col)

        f_col = QVBoxLayout()
        f_col.addWidget(QLabel("Flow Rate (mL/min):"))
        self.flow_value = QLabel("—")
        self.flow_value.setStyleSheet("font-weight: bold; font-size: 14pt;")
        f_col.addWidget(self.flow_value)
        readout_layout.addLayout(f_col)

        ph_col = QVBoxLayout()
        ph_col.addWidget(QLabel("pH:"))
        self.ph_value = QLabel("—")
        self.ph_value.setStyleSheet("font-weight: bold; font-size: 14pt;")
        ph_col.addWidget(self.ph_value)
        readout_layout.addLayout(ph_col)

        o2_col = QVBoxLayout()
        o2_col.addWidget(QLabel("Oxygen:"))
        self.oxygen_value = QLabel("—")
        self.oxygen_value.setStyleSheet("font-weight: bold; font-size: 14pt;")
        o2_col.addWidget(self.oxygen_value)
        readout_layout.addLayout(o2_col)

        readout_box.setLayout(readout_layout)
        main_layout.addWidget(readout_box)

        # ---------------- Graphical Readout (2x2) ----------------
        graph_box = QGroupBox("Graphical Readout")
        graph_grid = QGridLayout()

        self.plot_press = make_clean_plot(y_label=("Pressure", "mmHg"))
        self.plot_press.setTitle("Pressure")
        self.curve_press = self.plot_press.plot([], [], pen=pg.mkPen("r", width=2))
        graph_grid.addWidget(self.plot_press, 0, 0)

        self.plot_flow = make_clean_plot(y_label=("Flow Rate", "mL/min"))
        self.plot_flow.setTitle("Flow Rate")
        self.curve_flow = self.plot_flow.plot([], [], pen=pg.mkPen("g", width=2))
        graph_grid.addWidget(self.plot_flow, 0, 1)

        self.plot_ph = make_clean_plot(y_label=("pH", ""))
        self.plot_ph.setTitle("pH")
        self.curve_ph = self.plot_ph.plot([], [], pen=pg.mkPen("m", width=2))
        graph_grid.addWidget(self.plot_ph, 1, 0)

        self.plot_o2 = make_clean_plot(y_label=("Oxygen", ""))
        self.plot_o2.setTitle("Oxygen")
        self.curve_o2 = self.plot_o2.plot([], [], pen=pg.mkPen("c", width=2))
        graph_grid.addWidget(self.plot_o2, 1, 1)

        graph_box.setLayout(graph_grid)
        main_layout.addWidget(graph_box)

        # ---------------- Data containers ----------------
        self.max_points = 36000
        self.time_data = deque(maxlen=self.max_points)
        self.press_data = deque(maxlen=self.max_points)
        self.flow_data  = deque(maxlen=self.max_points)
        self.ph_data    = deque(maxlen=self.max_points)
        self.o2_data    = deque(maxlen=self.max_points)
        self.protocol_start_time = None

        # 10 Hz graph/CSV timer
        self.graph_timer = QTimer()
        self.graph_timer.timeout.connect(self.update_graph)

        # ---------------- Threads / Workers ----------------
        self.worker_thread = QThread()
        self.worker = SerialWorker()
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.start()

        self.sensor_thread = QThread()
        self.sensor_worker = SensorWorker()
        self.sensor_worker.moveToThread(self.sensor_thread)
        self.sensor_thread.start()

        # ---------------- Protocol Worker ----------------
        self.protocol_worker = ProtocolWorker()
        # Bind UI → protocol params
        self.protocol_worker.fill_speed = self.fill_speed_spin.value()
        self.protocol_worker.fill_time  = self.fill_duration_spin.value()
        self.protocol_worker.fill_max_pressure = float(self.fill_max_pressure_spin.value())
        self.protocol_worker.hold1_time = self.hold1_duration_spin.value()
        self.protocol_worker.void_speed = self.void_speed_spin.value()
        self.protocol_worker.void_time  = self.void_duration_spin.value()
        self.protocol_worker.void_min_pressure = float(self.void_min_pressure_spin.value())
        self.protocol_worker.hold2_time = self.hold2_duration_spin.value()

        self.fill_speed_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "fill_speed", v))
        self.fill_duration_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "fill_time", v))
        self.fill_max_pressure_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "fill_max_pressure", float(v)))
        self.hold1_duration_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "hold1_time", v))
        self.void_speed_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "void_speed", v))
        self.void_duration_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "void_time", v))
        self.void_min_pressure_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "void_min_pressure", float(v)))
        self.hold2_duration_spin.valueChanged.connect(lambda v: setattr(self.protocol_worker, "hold2_time", v))

        # Protocol signals → GUI
        self.protocol_worker.protocol_started.connect(self.disable_manual_controls)
        self.protocol_worker.protocol_paused.connect(lambda: self.log_message("Protocol paused."))
        self.protocol_worker.protocol_resumed.connect(lambda: self.log_message("Protocol resumed."))
        self.protocol_worker.protocol_stopped.connect(self.enable_manual_controls)
        self.protocol_worker.send_command_signal.connect(self.send_command)
        self.protocol_worker.log_signal.connect(self.log_message)
        self.protocol_worker.finished.connect(lambda: self.log_message("Protocol finished."))
        self.protocol_worker.update_speed_signal.connect(lambda s: self.motor_speed_value.setText(str(s)))

        # Sensor signals
        self.sensor_worker.sensor_data.connect(self._on_sensor_data)
        self.sensor_worker.sensor_data.connect(self.protocol_worker.on_sensor_sample)
        self.sensor_worker.connection_status.connect(self.update_sensor_connection_status)
        self.sensor_worker.error_occurred.connect(lambda m: self.log_message(f"Sensor Error: {m}"))

        # Sensor row buttons
        self.sensor_refresh_button.clicked.connect(self.refresh_sensor_ports)
        self.sensor_connect_button.clicked.connect(self.start_sensor_worker)
        self.sensor_disconnect_button.clicked.connect(self.stop_sensor_worker)

        # Pump row buttons
        self.refresh_ports_button.clicked.connect(self.refresh_ports)
        self.connect_button.clicked.connect(self.start_serial_worker)
        self.disconnect_button.clicked.connect(self.stop_serial_worker)

        # Manual pump control wiring
        self.set_speed_button.clicked.connect(self.handle_set_speed)
        self.direction_button.clicked.connect(self.toggle_pump_direction)
        self.start_pump_button.clicked.connect(self.start_pump)
        self.stop_pump_button.clicked.connect(self.stop_pump)

        # Stepper press/release
        self.stepper_forward_button.pressed.connect(lambda: self.sensor_worker.send_command("F"))
        self.stepper_forward_button.released.connect(lambda: self.sensor_worker.send_command("S"))
        self.stepper_reverse_button.pressed.connect(lambda: self.sensor_worker.send_command("B"))
        self.stepper_reverse_button.released.connect(lambda: self.sensor_worker.send_command("S"))

        # Protocol buttons
        self.start_protocol_button.clicked.connect(self.handle_start_protocol)
        self.pause_protocol_button.clicked.connect(self.handle_pause_protocol)
        self.stop_protocol_button.clicked.connect(self.protocol_worker.stop_protocol)

        # Connect worker signals
        self.connect_signal.connect(self.worker.run_connect)
        self.disconnect_signal.connect(self.worker.run_disconnect)
        self.send_command_signal.connect(self.worker.send_command)
        self.worker.connection_status.connect(self.update_connection_status)
        self.worker.response_received.connect(self.log_pump_response)
        self.worker.error_occurred.connect(self.log_error)
        self.worker.error_occurred.connect(self.handle_serial_error)

        # Logging + graphs tied to protocol
        self.protocol_worker.protocol_started.connect(self.start_graph_logging)
        self.protocol_worker.protocol_stopped.connect(self.stop_graph_logging)

        self.update_ui_state()

    # ---------------- Command wrapper ----------------
    def send_command(self, command: str):
        self._last_command = command
        self.send_command_signal.emit(command)

    # ---------------- UI Helpers ----------------
    def update_ui_state(self):
        self.connect_button.setEnabled(not self.is_connected)
        self.disconnect_button.setEnabled(self.is_connected)
        # enable pump group only if pump connected
        # (protocol start button also gated on pump connected)
        self.start_protocol_button.setEnabled(self.is_connected)
        self.refresh_ports_button.setEnabled(not self.is_connected)
        self.connection_led.set_color("green" if self.is_connected else "red")

        # Manual controls state
        enabled = self.is_connected
        for w in [self.speed_input, self.set_speed_button,
                  self.direction_button, self.start_pump_button, self.stop_pump_button,
                  self.stepper_forward_button, self.stepper_reverse_button]:
            w.setEnabled(enabled)

    def disable_manual_controls(self):
        for w in [self.speed_input, self.set_speed_button,
                  self.direction_button, self.start_pump_button, self.stop_pump_button,
                  self.stepper_forward_button, self.stepper_reverse_button]:
            w.setEnabled(False)
        self.start_protocol_button.setEnabled(False)
        self.pause_protocol_button.setEnabled(True)
        self.stop_protocol_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)
        self.sensor_disconnect_button.setEnabled(False)
        self.refresh_ports_button.setEnabled(False)
        self.log_message("Manual controls disabled (protocol running).")

    def enable_manual_controls(self):
        enabled = self.is_connected
        for w in [self.speed_input, self.set_speed_button,
                  self.direction_button, self.start_pump_button, self.stop_pump_button,
                  self.stepper_forward_button, self.stepper_reverse_button]:
            w.setEnabled(enabled)
        self.start_protocol_button.setEnabled(enabled)
        self.pause_protocol_button.setEnabled(False)
        self.pause_protocol_button.setText("Pause Protocol")
        self.stop_protocol_button.setEnabled(False)
        self.disconnect_button.setEnabled(True)
        self.update_sensor_ui_state()
        self.refresh_ports_button.setEnabled(not self.is_connected)
        self.is_pump_running = False
        self.motor_speed_value.setText("0")
        self.log_message("Manual controls re-enabled (protocol stopped).")

    # ---------------- Port Lists ----------------
    def refresh_ports(self):
        self.pump_port_selector.clear()
        try:
            ports = [port.device for port in serial.tools.list_ports.comports()]
            if not ports:
                self.pump_port_selector.addItem("No COM Ports found")
            else:
                self.pump_port_selector.addItems(ports)
            self.log_message("Serial ports refreshed.")
        except Exception as e:
            self.log_message(f"Error scanning for serial ports: {e}")
            self.pump_port_selector.addItem("Error scanning ports")

    def refresh_sensor_ports(self):
        self.sensor_port_selector.clear()
        try:
            ports = [p.device for p in serial.tools.list_ports.comports()]
            if not ports:
                self.sensor_port_selector.addItem("No COM Ports found")
            else:
                self.sensor_port_selector.addItems(ports)
            self.log_message("Sensor serial ports refreshed.")
        except Exception as e:
            self.sensor_port_selector.addItem("Error scanning ports")
            self.log_message(f"Error scanning sensor ports: {e}")

    # ---------------- Sensor auto-reconnect ----------------
    def _schedule_sensor_reconnect(self):
        if self.sensor_connected or self._sensor_connecting:
            return
        delay_ms = int(self._sensor_reconnect_delay_sec * 1000)
        self.log_message(f"Sensor auto-reconnect in {self._sensor_reconnect_delay_sec:.1f}s …")
        self._sensor_reconnect_timer.start(delay_ms)
        self._sensor_reconnect_delay_sec = min(
            self._sensor_reconnect_delay_sec * 1.7, self._sensor_reconnect_max_sec
        )

    def _cancel_sensor_reconnect(self):
        if self._sensor_reconnect_timer.isActive():
            self._sensor_reconnect_timer.stop()

    def _reset_sensor_reconnect_backoff(self):
        self._sensor_reconnect_delay_sec = self._sensor_reconnect_base_sec

    def _try_sensor_reconnect(self):
        if self.sensor_connected or self._sensor_connecting:
            return
        port = self._sensor_last_good_port or self.sensor_port_selector.currentText()
        if not port or "No COM Ports" in port or "Error" in port:
            self.refresh_sensor_ports()
            self._schedule_sensor_reconnect()
            return
        idx = self.sensor_port_selector.findText(port)
        if idx >= 0:
            self.sensor_port_selector.setCurrentIndex(idx)
        self.start_sensor_worker()

    # ---------------- Logging ----------------
    def log_message(self, message: str):
        timestamp = datetime.now().strftime("[%Y-%m-%d %H:%M:%S]")
        full_message = f"{timestamp} {message}"
        self.status_log.appendPlainText(full_message)
        self.csv_filename = self.log_filename.replace(".txt", ".csv")

        # Daily rollover
        current_day = datetime.now().strftime("%Y-%m-%d")
        if not hasattr(self, "_current_log_day") or self._current_log_day != current_day:
            os.makedirs("data", exist_ok=True)
            self._current_log_day = current_day
            new_timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            self.log_filename = os.path.join("data", f"bioreactor_log_{new_timestamp}.txt")
            self.csv_filename = self.log_filename.replace(".txt", ".csv")
            rollover_msg = f"[INFO] New log file created at {new_timestamp}\nPath: {self.log_filename}"
            self.status_log.appendPlainText(rollover_msg)
        try:
            with open(self.log_filename, "a", encoding="utf-8") as f:
                f.write(full_message + "\n")
        except Exception as e:
            self.status_log.appendPlainText(f"[LOG ERROR] Could not write to log file: {e}")

    def log_pump_response(self, response):
        if response:
            self.log_message(f"Pump response: {response}")
            if self.is_pump_running and self._last_command.startswith("X81E"):
                try:
                    speed = int(self._last_command[4:])
                    if self.pump_direction == "CCW":
                        speed = -speed
                    self.motor_speed_value.setText(str(speed))
                except ValueError:
                    pass

    def log_error(self, message):
        self.log_message(f"Error: {message}")

    # ---------------- Connections ----------------
    def start_serial_worker(self):
        port_name = self.pump_port_selector.currentText()
        if not port_name or "No COM Ports" in port_name or "Error" in port_name:
            self.log_message("Error: Please select a valid COM port.")
            return
        self.worker.port = port_name
        self.connect_signal.emit()

    def stop_serial_worker(self):
        self.disconnect_signal.emit()

    def start_sensor_worker(self):
        if self._sensor_connecting:
            return
        port = self.sensor_port_selector.currentText()
        if not port or "No COM Ports" in port or "Error" in port:
            self.log_message("Error: Please select a valid Sensor COM port.")
            return
        self._cancel_sensor_reconnect()
        self._sensor_connecting = True
        self.sensor_worker.port = port
        QTimer.singleShot(0, self.sensor_worker.run_connect)
        self.sensor_connect_button.setEnabled(False)
        self.sensor_refresh_button.setEnabled(False)

    def stop_sensor_worker(self):
        self._cancel_sensor_reconnect()
        self._sensor_user_stop = True
        QTimer.singleShot(0, self.sensor_worker.run_disconnect)
        self.sensor_disconnect_button.setEnabled(False)

    def update_sensor_ui_state(self):
        self.sensor_connect_button.setEnabled(not self.sensor_connected)
        self.sensor_disconnect_button.setEnabled(self.sensor_connected)
        self.sensor_refresh_button.setEnabled(not self.sensor_connected)

    def update_connection_status(self, is_connected):
        self.is_connected = is_connected
        self.update_ui_state()
        if is_connected:
            self.connection_led.set_color("green")
            self.log_message("Connected to pump.")
        else:
            self.connection_led.set_color("red")
            self.log_message("Disconnected from pump.")
            self.motor_speed_value.setText("0")

    def update_sensor_connection_status(self, is_connected: bool):
        self._sensor_connecting = False
        self.sensor_connected = is_connected
        self.update_sensor_ui_state()
        if is_connected:
            self.sensor_led.set_color("green")
            self.log_message("Sensor Arduino connected.")
            self._cancel_sensor_reconnect()
            self._reset_sensor_reconnect_backoff()
            self._sensor_last_good_port = self.sensor_port_selector.currentText()
        else:
            if self._sensor_user_stop:
                self._sensor_user_stop = False
                self.sensor_led.set_color("red")
                self.log_message("Sensor Arduino disconnected (by user).")
                return
            self.sensor_led.start_flashing_red()
            self.log_message("Sensor Arduino disconnected.")
            self._schedule_sensor_reconnect()

    # ---------------- Manual Pump Control ----------------
    def handle_set_speed(self):
        speed = self.speed_input.value()
        self.send_command(f"X81E{speed}")
        self.log_message(f"Sending command: X81E{speed}")
        if self.is_pump_running:
            self.motor_speed_value.setText(str(-speed if self.pump_direction == "CCW" else speed))

    def toggle_pump_direction(self):
        if self.pump_direction == "CW":
            self.pump_direction = "CCW"
            self.direction_button.setText("Direction: Counter-Clockwise")
            command = "X81C-"
        else:
            self.pump_direction = "CW"
            self.direction_button.setText("Direction: Clockwise")
            command = "X81C+"

        if self.is_connected and self.is_pump_running:
            self.send_command(command)
            self.log_message(f"Sending command: {command}")
            speed = self.speed_input.value()
            self.motor_speed_value.setText(str(-speed if self.pump_direction == "CCW" else speed))
        else:
            self.log_message(f"Internal direction set to {self.pump_direction}.")

    def start_pump(self):
        speed = self.speed_input.value()
        if self.pump_direction == "CW":
            self.send_command("X81C+")
            self.motor_speed_value.setText(str(speed))
        else:
            self.send_command("X81C-")
            self.motor_speed_value.setText(str(-speed))
        self.send_command(f"X81E{speed}")
        self.send_command("X81R")
        self.log_message("Sending command: X81R")
        self.is_pump_running = True

    def stop_pump(self):
        self.send_command("X81!")
        self.log_message("Sending command: X81!")
        self.is_pump_running = False
        self.motor_speed_value.setText("0")

    def handle_serial_error(self, message: str):
        self.log_message(f"Error: {message}")
        if "disconnected" in message.lower() or "failed to connect" in message.lower():
            if self.protocol_worker.running:
                self.protocol_worker.stop_protocol()
                self.log_message("Protocol aborted due to pump disconnection.")
            self.is_connected = False
            self.motor_speed_value.setText("0")
            self.update_ui_state()

    # ---------------- Protocol Buttons ----------------
    def handle_start_protocol(self):
        if not self.is_connected:
            self.log_message("Error: Cannot start protocol. Pump is not connected.")
            return
        self.protocol_worker.start_protocol()

    def handle_pause_protocol(self):
        if not self.protocol_worker.running:
            return
        if not self.protocol_worker.paused:
            self.protocol_worker.pause_protocol()
            self.pause_protocol_button.setText("Resume Protocol")
            self._accept_sensor_updates = False
            self._pause_graph_logging()
        else:
            self.protocol_worker.resume_protocol()
            self.pause_protocol_button.setText("Pause Protocol")
            self._accept_sensor_updates = True
            self._resume_graph_logging()

    # ---------------- Graph/CSV Handlers (10 Hz) ----------------
    def start_graph_logging(self):
        # clear buffers
        for deq in (self.time_data, self.press_data, self.flow_data, self.ph_data, self.o2_data):
            deq.clear()

        self.protocol_start_time = datetime.now()
        self.graph_timer.start(100)  # 10 Hz

        header_block = [
            [],
            [f"# New Protocol Run @ {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"],
            ["Time (s)", "Motor Speed (sps)", "Pressure (mmHg)", "Flow Rate (mL/min)", "pH", "Oxygen"]
        ]
        if not os.path.exists(self.csv_filename):
            with open(self.csv_filename, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerows(header_block)
        else:
            with open(self.csv_filename, "a", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerows(header_block)

        # clear curves
        self.curve_press.setData([], [])
        self.curve_flow.setData([], [])
        self.curve_ph.setData([], [])
        self.curve_o2.setData([], [])

        self._accept_sensor_updates = True
        self.log_message(f"Graph + CSV logging started → {self.csv_filename}")

    def stop_graph_logging(self):
        self.graph_timer.stop()
        self._accept_sensor_updates = False
        self._clear_sensor_labels()
        self.log_message("Graph + CSV logging stopped.")

    def _pause_graph_logging(self):
        if self.graph_timer.isActive():
            self.graph_timer.stop()

    def _resume_graph_logging(self):
        self.graph_timer.start(100)

    def update_graph(self):
        if not self.protocol_start_time:
            return
        t = (datetime.now() - self.protocol_start_time).total_seconds()

        # motor speed from label
        try:
            speed = int(self.motor_speed_value.text())
        except Exception:
            speed = 0

        def _val(lbl):
            txt = lbl.text()
            try:
                return float(txt) if txt not in ["—", ""] else float('nan')
            except Exception:
                return float('nan')

        P = _val(self.pressure_value)
        F = _val(self.flow_value)
        PH = _val(self.ph_value)
        O2 = _val(self.oxygen_value)

        self.time_data.append(t)
        self.press_data.append(P)
        self.flow_data.append(F)
        self.ph_data.append(PH)
        self.o2_data.append(O2)

        self.curve_press.setData(self.time_data, self.press_data)
        self.curve_flow.setData(self.time_data, self.flow_data)
        self.curve_ph.setData(self.time_data, self.ph_data)
        self.curve_o2.setData(self.time_data, self.o2_data)

        with open(self.csv_filename, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([f"{t:.2f}", speed, P, F, PH, O2])

    # ---------------- Sensor UI helpers ----------------
    def _on_sensor_data(self, pressure: float, flow: float, ph: float, oxygen: float):
        if not self._accept_sensor_updates:
            return
        self.pressure_value.setText(f"{pressure:.2f}")
        self.flow_value.setText(f"{flow:.2f}")
        self.ph_value.setText(f"{ph:.2f}")
        self.oxygen_value.setText(f"{oxygen:.2f}")

    def _clear_sensor_labels(self):
        self.pressure_value.setText("—")
        self.flow_value.setText("—")
        self.ph_value.setText("—")
        self.oxygen_value.setText("—")

    # ---------------- Close ----------------
    def closeEvent(self, event):
        try:
            self.stop_serial_worker()
        except Exception:
            pass
        try:
            self.stop_sensor_worker()
        except Exception:
            pass
        self._cancel_sensor_reconnect()
        self.worker_thread.quit()
        self.worker_thread.wait()
        self.sensor_thread.quit()
        self.sensor_thread.wait()
        event.accept()

# -------------------------- Main ----------------------------------
if __name__ == "__main__":
    app = QApplication(sys.argv)

    pix = QPixmap()
    splash = QSplashScreen(pix)
    splash.showMessage("Starting…", Qt.AlignmentFlag.AlignBottom | Qt.AlignmentFlag.AlignHCenter)
    splash.show()
    app.processEvents()

    def splash_update(msg: str):
        splash.showMessage(msg, Qt.AlignmentFlag.AlignBottom | Qt.AlignmentFlag.AlignHCenter)
        app.processEvents()

    window = BioreactorApp(progress_cb=splash_update)
    window.setWindowState(Qt.WindowState.WindowMaximized)
    window.show()
    splash.finish(window)

    sys.exit(app.exec())

