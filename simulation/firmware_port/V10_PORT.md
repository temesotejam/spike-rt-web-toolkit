# V10 front firmware port (2026-12-24)

The selected edge-align-soft controller from feature/lr-v10-field-diagnosis at a04b98dc10ed500379bf806f3e8cf92c581571ba is ported to the actual front firmware. Rear/grid firmware stays V9. The early and middle straight permit small errors (normalized deadband 4), reduce differentiated steering and gain; final red approach and branch/edge safety checks remain. Corner false-turn release requires line presence and quiet heading, and turn caps remain conservative.

Host parity tests used the actual V10 C source, 80 mm sensor-forward offset, 24 mm spacing, v9 rear. The host runner's legacy candidate name ported-v9-fused:baseline is relabeled ported-v10-fused:baseline in the attached aggregate CSVs. Battery API host stubs return simulated/placeholder values only; they do not simulate power faults.

| Cases | Front | Full |
|---|---:|---:|
| Normal 16 | 16/16 | 15/16 |
| Additional disturbance 16 | 12/16 | 11/16 |
| Combined | 28/32 | 26/32 |
| V9 combined comparison | 28/32 | 23/32 |

All recorded outcomes match the selected simulation candidate. Normal mean front time 104.88 s versus V9 107.79 s; first straight mean 178.80 versus 140.21 mm/s. Mean absolute consecutive 100 ms common motor command delta 2.72 versus 10.04 dps (core straight). These are simulation metrics, not real-world results. Severe color dilution failures are not solved. Physical Hub power-off and driver faults are not simulated.

Diagnostics: add six columns to existing 58-column CSV, format 9, retained in the same RAM ring (10 Hz target, 1800 records). The fields are battery_mv, battery_ma, route_state, corner_count, gain_mode, corner_turning. Read battery during logging, not on every 100 Hz control tick. **Do not attach USB while driving.** Connect only after stopping and export through D (all or pages). No new live diagnostic transmission, no persistent storage; complete power loss clears the RAM log as accepted. Voltage 0 = unavailable, current 0 = idle or unavailable. A transient may not appear in a 10 Hz log.

Main task stack 4096 -> 6144 bytes as a precaution; oversized syslog argument lists are bounded. Neither change establishes a cause of the reported physical shutdown. Existing USB worker and page retry remain. Mock tests check 629 rows x 64 columns, partial writes, error, and retry, preserving earlier column order. Actual USB and battery behavior remain unverified.
