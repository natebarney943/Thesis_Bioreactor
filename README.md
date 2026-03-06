# Bioreactor App v8

- Live readouts for pump speed, temperature, and **6 pressure + 6 flow channels by default** (configurable in `bioreactor_app/config.json`).
- Tabbed 2×3 plots per page (pressures on the top row, flows on the bottom row).
- **Flows-only** smoothing toggle (5-point moving average) for plots and live readouts; all other channels remain raw.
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
