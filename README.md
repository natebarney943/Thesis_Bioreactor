# Bioreactor App v8

- Live readouts for pump speed, temperature, and **6 pressure + 6 flow channels by default** (configurable in `bioreactor_app/config.json`).
- Tabbed 2×3 plots per page (pressures on the top row, flows on the bottom row).
- **Flows-only** smoothing toggle (5-point moving average) for plots and live readouts; all other channels remain raw.
- Automatic pump flow control averages all currently valid signed flow readings and ramps the flow setpoint at 4 uL/min per second. After reaching the target, it controls from a rolling 10-second average and adjusts RPM at 1 Hz. Submit a target from the Pump Controls panel; manual RPM, Stop, or direction changes disable automatic control.
- Only detected flow-sensor channels with finite readings outside the ±1 uL/min exclusion band contribute to the average. The Arduino removes a sensor after three consecutive failed reads and rescans inactive channels every five seconds for reconnected or newly attached sensors.
- The pump calibration is the `FLOW_PER_RPM` constant in `bioreactor_app/app.py` (default `4.7 uL/min/RPM`). If every flow reading is invalid or stale, automatic control holds the last RPM and displays an alarm.
- Displayed and recorded temperature is the average of every flow sensor returning a valid temperature reading in the current Arduino sampling window.
- Recording: grouped by timestamp with **millisecond bucketing** (default 100 ms) so multiple samples per second are preserved while aligning channels that arrive within the same time window. Recordings are saved automatically in the `Recordings` folder.

## CSV schema
`timestamp_iso,pressure1_mmHg,pressure2_mmHg,pressure3_mmHg,pressure4_mmHg,pressure5_mmHg,pressure6_mmHg,flow1_uL_min,flow2_uL_min,flow3_uL_min,flow4_uL_min,flow5_uL_min,flow6_uL_min,tempC`

## Expected serial prefixes (case-insensitive)
`Pressure1:`–`Pressure6:`, `Flow1:`–`Flow6:`, `Temperature1:`

## Bulk data line (case-insensitive)
`Data:` followed by comma-separated values in this order:
`flow1..flow6, pressure1..pressure6, temperature`

## Run
```bash
python run.py
```

## Library versions

### Python
- Python: 3.12
- matplotlib: 3.9.2
- pyserial: 3.5
- tkinter: Tcl 8.6 / Tk 8.6

### Arduino
- Arduino IDE: 2.3.7
- HX711 (Rob Tillaart): 0.6.3
- sensirion-lf (Johannes Winkelmann): 0.0.1
