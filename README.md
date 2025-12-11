# Bioreactor App v7a

- Two pressures (Pressure1/2), two flows (Flow1/2), one temperature (Temperature1) live readout.
- 2×2 plots (P1, P2, F1, F2) in the same area as before.
- **Flows-only** smoothing toggle (5-point moving average) for plots and live readouts; all other channels remain raw.
- Recording: grouped by timestamp with **millisecond bucketing** (default 100 ms) so multiple samples per second are preserved while aligning channels that arrive within the same time window.

## CSV schema
`timestamp_iso,pressure1_mmHg,pressure2_mmHg,flow1_uL_min,flow2_uL_min,tempC`

## Expected serial prefixes (case-insensitive)
`Pressure1:`, `Pressure2:`, `Flow1:`, `Flow2:`, `Temperature1:`

## Run
```bash
python run.py
