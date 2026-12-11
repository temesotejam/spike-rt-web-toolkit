# Line tracer simulation

## Validation protocol
- Preserve main until validation passes.
- Separate recorded sensor replay from closed-loop simulation.
- Use 88 mm wheel diameter and 144 mm track as provisional geometry.
- Compare 100, 150, 200, 250 and 300 mm/s targets.
- Evaluate lateral error, recovery direction, recovery success, completion and time.
- Do not treat simulated completion as hardware validation.
- Calibrate motor dynamics and sensor response from actual logs before claiming predictive accuracy.

## Firmware parity (2026-12-11)
The existing Python Controller is an experimental comparison controller, not a port of PID_Line_Tracer_V2.c. Its visibility threshold (85), offset/yaw steering, four-second search and 350 ms rejoin differ from the firmware's state classification, PID, three-second/120 mm recovery bounds and 600 ms rejoin. Existing completion rates must not be attributed to the firmware.

Next validation target: execute the firmware control logic in a host harness with simulated sensor, encoder and motor interfaces; compare against the experimental Python controller under identical conditions. Preserve the existing 10 Hz logging contract and keep hardware validation separate. Goal Hunter integration is deferred until line tracing is practical.
