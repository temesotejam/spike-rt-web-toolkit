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

## R-course branch steering and opposite-edge rejoin (2026-12-17)
- Experimental branch assist adds a bounded left steering bias (-20 dps) only after qualified blue while waiting for event 2, only during normal line tracking, for at most 350 ms or 80 mm. It cannot retrigger in the same route stage. This is local color feedback, not map navigation.
- Cap base wheel speed at 85 dps only during an active edge crossing. Optional recovery exit accepts three stable observations of the full opposite edge, returns to the existing signed normal controller, and preserves the target edge. Neither feature changes the default build.
- Pinned primary candidate `branch_rejoin`: same 185/100/95/225 dps speed limits, 25 dps / 350 ms partial crossing, 35 dps full crossing bias, 100 ms gap, 90° first-corner trigger, T2=0.3 s after qualified blue-to-black, T6=3 s, T7=2 s, 65° final-corner trigger, minimum small-loop yaw 300° and distance 500 mm. The alternative `branch_yaw_anchor` instead permits lap arming during blue, with a 280° / 1400 mm gate and opposite-edge rejoin disabled. All parameters are opt-in.
- Local closed-loop host evaluation: previous color/gap candidate 3/9 strict passes, primary 7/9, alternative 6/9. Primary nominal time 123.903 s vs previous 121.002 s; nominal maximum chassis distance 4.0 px (16 mm), small-loop revolutions 1.207. Primary failures: +3° initial heading and 1 px sensor footprint.
- A separate 14-case holdout (not used for selecting the candidates) covers ±2/±6 mm, ±1.5/±5°, 23/25 mm center spacing, and all four ±4 mm/±3° combinations. Previous 2/14, primary 8/14, alternative 6/14 strict passes locally. Thus the primary passes 15/23 total, but sensitivity is not monotonic and still needs work. It is not ready for hardware promotion. The 9-case primary regression is checked in CI, and the holdout is published separately as `r_course_holdout.json`.

## R-course calibrated IMU/encoder heading fusion (2026-12-17)
- Optional `ROUTE_IMU_HEADING=1` fuses **relative yaw increments** for route corner and lap events. `ROUTE_IMU_WEIGHT=0.5f` weights the fresh calibrated gyro and encoder equally. Default remains encoder-only; ordinary line PID and distance odometry are unchanged. Before using the IMU, stand still for gyro bias calibration (400 samples / nominally 1 s at 400 Hz). If the IMU is uncalibrated, repeated, stale (>20 ms), has a sampling discontinuity, or produces an implausible angle/rate, the estimator uses encoder increments and rebases the next valid gyro sample without snapping to a different absolute heading.
- `simulation/host/check_route_imu.py` compiles the actual firmware and executes four pinned builds: each previous candidate (`branch_rejoin`, `branch_yaw_anchor`) with encoder-only and 50% fusion. Use `python simulation/host/check_route_imu.py` after raster reconstruction. The separate CI job `imu-validation` runs the heading unit tests and 168 unique closed-loop trials (42 conditions per build; nominal is shared across matrices). It publishes `r_course_imu_validation.json` and per-condition traces. All paired tests use a 1.5 s initial stationary delay, except the uncalibrated case (200 ms); host timestamps therefore include this delay. The existing original line-simulation workflow remains unchanged in its original job.
- Host-only provisional plant stress includes motor time constant ±20%, one wheel's effective ground radius ±2% (encoder still reports motor angle), sensor forward offset 33/37 mm (nominal 35 mm), RGB gain ±5% (10 stress plus nominal). The independent gyro matrix includes pre-start bias ±1.5 dps, post-start residual drift ±0.1 dps, 0.3–1 s simulated sample dropouts at different route segments, dropout combined with one wheel radius mismatch, and uncalibrated fallback. These are selected stress cases, not measured IMU accuracy or hardware failure rates.
- Local strict-pass results (same gates as previous R-course experiments):

  | Candidate | Original geometry | Extra geometry | Plant (incl. nominal) | Gyro |
  |---|---:|---:|---:|---:|
  | branch_rejoin / encoder | 7/9 | 8/14 | 2/11 | 8/9 |
  | branch_rejoin / 50% fusion | 7/9 | 8/14 | 3/11 | 8/9 |
  | branch_yaw_anchor / encoder | 6/9 | 6/14 | 6/11 | 8/9 |
  | branch_yaw_anchor / 50% fusion | 6/9 | 6/14 | 8/11 | 9/9 |

  Both fused candidates trigger event 1 in all four wheel-radius cases, versus none with encoder-only. The yaw-anchor variant completes two of those four entire routes and passes the dropout/reacquisition checks. The primary branch-rejoin variant remains stronger on the original geometry matrix; no single candidate wins all matrices. Do not select a candidate based on known test perturbation at runtime, or promote to main/hardware. Remaining failures include slower motor response, some wheel-radius signs, and 1 px footprint.
