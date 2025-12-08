# Thesis Bioreactor — Tkinter Package (Latest)

**Key features**
- Serial worker thread parses `Pressure:` and `pH:` lines from Arduino
- Port selectors with Refresh; separate Arduino and Pump connections
- Readouts: Pump speed (steps/s), Pressure (mmHg), pH
- Plots: Pressure & pH; 60 s rolling window (constant memory)
- Stepper controls: Pulse; Forward/Backward press-and-hold; Stop
- Distance & BPM entries submit on Enter
- Pump controls: Direction toggle (CW/CCW), Start, Stop, RPM entry (Enter)
  - RPM clamped to [0, 150], converted to steps/s with factor 3200/60
  - Commands end with CR: Start `X81C+`, Reverse `X81C-`, Stop `X81!`, Speed `X81E<steps>`
- **Recording toggle**: Start/Stop Recording (append-only CSV)
  - Columns: `timestamp_iso, pressure_mmHg, pH`
  - One row per incoming event; pressure and pH recorded independently

**Run**
```bash
pip install matplotlib pyserial
python run.py
```
