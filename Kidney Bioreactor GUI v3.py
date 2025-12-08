import serial
import time
from datetime import datetime
import tkinter as tk
from tkinter import ttk
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import pandas as pd
from tkinter import messagebox
from tkinter import scrolledtext
from tkinter import filedialog

# Set up Arduino serial communication
ARD_SERIAL_PORT = 'COM5'  # Change to correct COM port
BAUD_RATE = 9600
ard_ser = None

# Initialize second serial port for peristaltic pump
PUMP_SERIAL_PORT = 'COM8'
try:
    pump_ser = serial.Serial(PUMP_SERIAL_PORT, BAUD_RATE, timeout=1)
    pump_connection_status = f"Pump connected to {PUMP_SERIAL_PORT}"
except serial.SerialException:
    pump_connection_status = f"Pump not connected to {PUMP_SERIAL_PORT}"
    pump_ser = None

try:
    ard_ser = serial.Serial(ARD_SERIAL_PORT, BAUD_RATE, timeout=1)
    connection_status = f"Arduino connected to {ARD_SERIAL_PORT}"
except serial.SerialException:
    connection_status = f"Arduino not connected to {ARD_SERIAL_PORT}"
    ard_ser = None

# Peristaltic Pump Control Functions
def send_command_pump(command):
    if pump_ser:
        pump_ser.write((command + '\r').encode())
        time.sleep(0.1)

def set_pump_speed(speed):
    speed_steps = int(speed * (3200 / 60))
    speed_steps = min(max(speed_steps, 0), 3200)
    send_command_pump(f"X81E{speed_steps}")

def move_pump_clockwise():
    send_command_pump("X81C+")

def move_pump_counter_clockwise():
    send_command_pump("X81C-")

def stop_pump():
    send_command_pump("X81!")

# Send control command
def send_command(command):
    if ard_ser:
        ard_ser.write(command.encode())
        time.sleep(0.1)

# Send ENTER/RETURN to Arduino for calibration steps
def send_enter():
    send_command('\n')

# Export data function
def export_data():
    df = pd.DataFrame({
        'Pressure Time (s)': press_time_values_storage,
        'Pressure (mm Hg)': pressure_values_storage,
        'pH Time (s)': ph_time_values_storage,
        'pH': ph_values_storage
    })
    date_str = datetime.now().strftime("%m.%d.%y")
    default_filename = f"Bioreactor_data_{date_str}.xlsx"
    file_path = filedialog.asksaveasfilename(
        initialfile=default_filename,
        defaultextension=".xlsx",
        filetypes=[("Excel Files", "*.xlsx"), ("All Files", "*.*")],
        title="Save as"
    )
    if file_path:
        try:
            df.to_excel(file_path, index=False)
            messagebox.showinfo("Data Exported", f"Data successfully exported to:\n{file_path}")
        except Exception as e:
            messagebox.showerror("Error", f"An error occurred while exporting data: {e}")

# Data storage
pressure_values_storage = []
press_time_values_storage = []
pressure_values = []
press_time_values = []
ph_values_storage = []
ph_time_values_storage = []
ph_values = []
ph_time_values = []

start_time = 0
interval = 50  # ms

def read_arduino_output():
    global start_time
    if ard_ser and ard_ser.in_waiting > 0:
        response = ard_ser.readline().decode('utf-8').strip()
        if start_time == 0:
            start_time = time.time()
        if response.startswith("Pressure:"):
            press_val = float(response.split(':')[1].strip())
            t = time.time() - start_time
            pressure_values.append(press_val)
            pressure_values_storage.append(press_val)
            press_time_values.append(t)
            press_time_values_storage.append(t)
            latest_pressure.set(f"{press_val:.1f}")
            update_graph("pressure")
        elif response.startswith("pH:"):
            pH_val = float(response.split(':')[1].strip())
            if pH_val != 0:
                t = time.time() - start_time
                ph_values.append(pH_val)
                ph_values_storage.append(pH_val)
                ph_time_values.append(t)
                ph_time_values_storage.append(t)
                latest_ph.set(f"{pH_val:.2f}")
                update_graph("pH")
        else:
            messagebox_text.insert('end', response + "\n")
            messagebox_text.see('end')
    root.after(interval, read_arduino_output)

# GUI setup
root = tk.Tk()
style = ttk.Style()
style.theme_use('xpnative')
root.title("Kidney Bioreactor Control Panel")
root.state('zoomed')

# Configure grid: 4 rows, 1 column
root.grid_rowconfigure(0, weight=0)   # top bar
root.grid_rowconfigure(1, weight=0)   # live readout
root.grid_rowconfigure(2, weight=1)   # graphs
root.grid_rowconfigure(3, weight=0)   # message box
root.grid_rowconfigure(4, weight=0)   # controls
root.grid_columnconfigure(0, weight=1)

# Top bar: Export, Enter buttons, status
top_bar = ttk.Frame(root)
top_bar.grid(row=0, column=0, sticky='ew', padx=10, pady=5)

ttk.Button(top_bar, text="Export Data", command=export_data, width=12).pack(side='left')
ttk.Button(top_bar, text="Start", command=send_enter, width=8).pack(side='left', padx=5)

status_frame = ttk.Frame(top_bar)
status_frame.pack(side='right')

ttk.Label(status_frame, text=connection_status,
          foreground="green" if "connected" in connection_status.lower() else "red").pack()
ttk.Label(status_frame, text=pump_connection_status,
          foreground="green" if "connected" in pump_connection_status.lower() else "red").pack()

# Live readout frame
latest_pressure = tk.StringVar(value="N/A")
latest_ph = tk.StringVar(value="N/A")

readout_frame = ttk.LabelFrame(root, text="Live Readout")
readout_frame.grid(row=1, column=0, sticky='nw', padx=10, pady=5)

ttk.Label(readout_frame, text="Pressure (mm Hg):").grid(row=0, column=2, sticky='e')
ttk.Label(readout_frame, textvariable=latest_pressure, foreground='blue').grid(row=0, column=3, sticky='w')

ttk.Label(readout_frame, text="pH:").grid(row=0, column=4, sticky='e')
ttk.Label(readout_frame, textvariable=latest_ph, foreground='blue').grid(row=0, column=5, sticky='w')

# Graph area: pressure and pH stacked vertically
graph_frame = ttk.Frame(root)
graph_frame.grid(row=2, column=0, sticky='nsew', padx=10, pady=5)
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6, 7))
line1, = ax1.plot([], [], 'r-', label='Pressure')
ax1.set_ylabel("Pressure (mm Hg)")
line2, = ax2.plot([], [], 'r-', label='pH')
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("pH")
plt.tight_layout(rect=[0, 0.03, 1, 1])
fig.subplots_adjust(bottom=0.15)

canvas = FigureCanvasTkAgg(fig, master=graph_frame)
canvas.get_tk_widget().pack(fill='both', expand=True)

# Graph update function
def update_graph(graph):
    max_points = 200
    # Trim arrays
    if len(press_time_values) > max_points:
        excess = len(press_time_values) - max_points
        del press_time_values[:excess]
        del pressure_values[:excess]
    if len(ph_time_values) > max_points:
        excess = len(ph_time_values) - max_points
        del ph_time_values[:excess]
        del ph_values[:excess]
    # Update lines
    line1.set_data(press_time_values, pressure_values)
    line2.set_data(ph_time_values, ph_values)
    ax1.relim(); ax1.autoscale_view(); ax1.set_ylim(0, 200)
    ax2.relim(); ax2.autoscale_view(); ax2.set_ylim(0, 15)
    canvas.draw()

# Message box
frame2 = ttk.Frame(root)
frame2.grid(row=3, column=0, padx=10, pady=5)
messagebox_text = scrolledtext.ScrolledText(frame2, height=6)
messagebox_text.pack(fill='x')

# Controls: Pulse width, BPM, Stepper, Pump
controls_frame = ttk.Frame(root)
controls_frame.grid(row=4, column=0, sticky='ew', padx=10, pady=5)
for col in range(4):
    controls_frame.grid_columnconfigure(col, weight=1)

# Pulse width control
width_bpm_frame = ttk.Frame(controls_frame)
width_bpm_frame.grid(row=0, column=0, columnspan=4, pady=5)


distance_label = ttk.Label(width_bpm_frame, text="Pulse width (mm):")
distance_label.pack(side='left', padx=5)
distance_entry = ttk.Entry(width_bpm_frame, width=6)
distance_entry.pack(side='left', padx=5)
distance_entry.bind("<Return>", lambda event: send_distance())

def send_distance():
    distance = distance_entry.get()
    send_command('D')
    send_command(f'{distance}')
    distance_entry.delete(0, 'end')

# BPM control
bpm_label = ttk.Label(width_bpm_frame, text="BPM:")
bpm_label.pack(side='left', padx=5)
bpm_entry = ttk.Entry(width_bpm_frame, width=6)
bpm_entry.pack(side='left', padx=5)
bpm_entry.bind("<Return>", lambda event: send_bpm())

def send_bpm():
    bpm = bpm_entry.get()
    send_command('H')
    send_command(f'{bpm}')
    bpm_entry.delete(0, 'end')

# Stepper control buttons
stepper_btn_frame = ttk.Frame(controls_frame)
stepper_btn_frame.grid(row=1, column=0, columnspan=4, pady=5)
for text, cmd in [("Pulse", 'C'), ("Stop Motion", 'S')]:
    ttk.Button(stepper_btn_frame, text=text, command=lambda c=cmd: send_command(c), width=15).pack(side='left', padx=5)

reverse_btn = ttk.Button(stepper_btn_frame, text="Reverse", width=15)
reverse_btn.bind("<ButtonPress>", lambda e: send_command('B'))
reverse_btn.bind("<ButtonRelease>", lambda e: send_command('S'))
reverse_btn.pack(side='left', padx=5)

forward_btn = ttk.Button(stepper_btn_frame, text="Forward", width=15)
forward_btn.bind("<ButtonPress>", lambda e: send_command('F'))
forward_btn.bind("<ButtonRelease>", lambda e: send_command('S'))
forward_btn.pack(side='left', padx=5)

# Pump controls
pump_frame = ttk.Frame(controls_frame)
pump_frame.grid(row=2, column=0, columnspan=4, pady=10, sticky='ew')
pump_speed_frame = ttk.Frame(pump_frame)
pump_speed_frame.pack(padx=5, pady=5)
ttk.Label(pump_speed_frame, text="Pump Speed (rpm):").pack(side='left')
pump_speed_entry = ttk.Entry(pump_speed_frame, width=6)
pump_speed_entry.pack(side='left', padx=5)
pump_direction = tk.StringVar(value="clockwise")

def start_pump():
    try:
        speed = float(pump_speed_entry.get())
        set_pump_speed(speed)
        if pump_direction.get() == "clockwise":
            move_pump_clockwise()
        else:
            move_pump_counter_clockwise()
    except ValueError:
        messagebox.showerror("Error", "Invalid pump speed")

def toggle_pump_direction():
    new_direction = "counter-clockwise" if pump_direction.get() == "clockwise" else "clockwise"
    pump_direction.set(new_direction)
    if pump_ser:
        start_pump()

pump_buttons = ttk.Frame(pump_frame)
pump_buttons.pack(pady=5)
ttk.Button(pump_buttons, text="Start", command=start_pump, width=10).pack(side='left', padx=2)
ttk.Button(pump_buttons, text="Stop", command=stop_pump, width=10).pack(side='left', padx=2)
ttk.Button(pump_buttons, text="Toggle Dir", command=lambda: toggle_pump_direction() if pump_ser else None, width=10).pack(side='left', padx=2)

# Start reading loop
root.after(interval, read_arduino_output)
root.mainloop()

if ard_ser: ard_ser.close()
if pump_ser: pump_ser.close()
