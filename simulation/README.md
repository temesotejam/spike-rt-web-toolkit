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

## R-course color-anchor and robustness experiment (2026-12-17)
- Keep the successful timer-only R-course configuration (`90°, T2=4 s, T6=3 s, T7=3 s, final=80°, 25 dps partial bias, 350 ms`) as the nominal regression gate. All route experiments remain opt-in; main is unchanged.
- The optional `ROUTE_T2_COLOR_ANCHOR=1` waits for qualified blue then black at the large-loop entry; T2 becomes a post-clear delay. The default retains the event-1 timer. This experimental anchor does not use map coordinates.
- `compile_check.py` produces `r_course_robustness.json` and per-case traces. Each pinned candidate is tested unchanged on nominal, start lateral ±4 mm, start heading ±3°, 22/26 mm center spacing, and 1/5 px footprint, one variable at a time. These are provisional stress conditions, not measured tolerances.
- A strict pass requires checkpoint and markers 1–9 in order, exactly events 1–8, one small-loop lap, no crossing failure or line-lost stop, normal host exit, and max sampled chassis distance from the actual black/blue markings ≤6 px (24 mm). A marker pass after multiple loops is rejected. A nominal baseline regression fails CI; remaining stress failures are reported rather than hidden. Do not interpret CI success as robust completion or hardware readiness.
- Local replay reproduced the previous nominal 123.103 s host-clock trace. Color anchoring found a 121.002 s nominal trace and additional individual perturbation successes, but no candidate passed all nine cases. Start/spacing failures around events 1 and 2 and later loop exits remain open; do not promote to main.
- A further opt-in `ROUTE_CROSS_GAP_US=100000` variant tolerates a 100 ms observation gap during edge crossing, releasing the crossing bias and retaining the original total time and distance bounds. Local replay of the same color-footprint candidate increased strict passes from 2 to 3 of 9 (nominal, −4 mm start, 5 px footprint). Gap handling defaults to zero tolerance, and the original edge-crossing behavior is covered by existing tests.
