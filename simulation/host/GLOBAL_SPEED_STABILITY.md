# Whole-route L/R speed and stability — simulation only (2026-12-17)

Selected experimental configuration: **global_lr_guarded**. Previous selected: `lr_r_only_odo16_l80`. Main source blob `06e78f6db31a361d09b05da5d617afb1474e05eb` is unchanged.

## Changes and evidence

- L final straight supplementary window follows the observed final corner, starts after 350 mm (previous 500 mm), tapers to zero by 1300 mm (previous 800 mm), leaving a 350 mm taper. R retains its prior final window. Existing stable optical edge, heading/rate, steering, error, crossing and recovery restrictions are retained; existing 405 dps command ceiling is unchanged.
- L outer arc (WAIT_FINAL_90): curvature-preserving scaling of both positive wheel commands up to 30%, capped at 250 dps per wheel for this increment. Require observed expected-edge contrast >=28/100, error <34, derivative <450, curvature magnitude <8/m and 30 consecutive eligible ticks. No observed edge, crossing/settling, blue/junction ambiguity, opposite edge, recovery or uncertain launch => no boost. When the late T6 distance gate needed adjusted timing because yaw sources differed, disable the extra L outer-arc acceleration for the rest of the run.
- R adds the outer arc to the prior two arc-state windows, up to 40% scaling and 250 dps cap, contrast >=30/100, error <34, derivative <450, curvature magnitude <8/m, 12 consecutive eligible ticks and 1.8/s rise. No relaxation of edge confirmation, blue/ambiguity/recovery gates or prior odometry-uncertainty latch. Target speed is not the measured vehicle speed.
- R straight reference after the observed first corner: between 150 and 600 mm, only while straight, matched expected edge, low measured yaw rate (<5 deg/s), low curvature (<0.6/m), no blue or recovery, adjust corner yaw reference by a bounded residual (±12 deg per residual before 0.5 s filter). This anchors turn detection to local line evidence; it is not ground-truth position correction nor a guarantee of accurate global odometry.
- L T6 nominal 220 mm remains unchanged unless valid gyro and encoder wrapped yaw differ >30 deg; then allow 230 mm before requesting the crossing. Existing maximum time/travel, target-edge acquisition, sound confirmation and recovery remain. The 30-degree/10-mm adjustment is a simulation-derived conditional hypothesis, not a physical calibration.
- More aggressive symmetric arc acceleration worsened L; 35/36 in measured envelope, with one extra lap or crossing failure. Shortening eligibility to 12 ticks and applying 40% to both courses gave L 12/14 in wider stress screening. Rejected.
- R calibration-anchor caps (65% or 85% of calibrated span) did not resolve the remaining early failure. R first-corner reference correction did (fresh matrix 24/24). Adaptive color behavior inherited; no claim of identifying the actual color sensor model.
- Nominal diagnostic samples showed opposite-edge evidence during about half of the small-circle samples (L 54%, R 51% in 0.2 s samples); blindly increasing velocity there is inappropriate. Curved-segment medians remain near 75–76 mm/s: faster small-circle tracing still needs improvement. No added steering-only blind segment or relaxed lap rule.

## Regression outcomes

| Matrix | Previous L | Previous R | Guarded L | Guarded R |
|---|---:|---:|---:|---:|
| Measured discrepancy envelope | 36/36 | 36/36 | 36/36 | 36/36 |
| Subtle compound disturbance | 35/36 | 36/36 | 36/36 | 36/36 |
| Mixed placement | 24/24 | 24/24 | 24/24 | 24/24 |
| Severe R initial placement | – | 42/42 | – | 42/42 |
| Previous fresh compound | 24/24 | 23/24 | 24/24 | 24/24 |
| **Total (excluding nominal)** | | **280/282** | | **282/282** |
| New unseen compound (predeclared before choosing final candidate) | 23/24 | 23/24 | 23/24 | 23/24 |

Same case labels, profiles, environment variables and checker as prior 282 conditions; exact environment dictionary equivalence verified for each test. Nominal L/R also pass. The two preceding failures are resolved, and the temporary balanced combined variant-created L late-crossing failure is resolved by the late uncertainty guard. On the newly defined matrix, both old and selected have the same two failures: L unseen2_2 early crossing lost target after 22 mm, R unseen5_2 reaches red after ~2.19 wraps of the small loop (invalid; not counted as success). Thus total 328/330 across both disturbance matrices, compared with 326/330; these are deterministic scenario outcomes, not field success probabilities. The new cases vary six calibrations, four placements, optical sigma, sensor mounting, motor response, subtle illumination, opposite wheel scale, and gyro drift.

| Run-relative elapsed time (s) | Previous L | Guarded L | Previous R | Guarded R |
|---|---:|---:|---:|---:|
| Nominal | 96.002 | 95.602 | 94.502 | 91.502 |
| Measured-envelope median | 98.252 | 96.852 | 95.302 | 94.852 |
| Subtle median | 97.302 | 96.652 | 96.202 | 94.902 |
| Mixed median | 104.502 | 104.102 | 99.652 | 99.652 |
| Fresh median | 101.502 | 101.402 | 98.802 | 99.002 |
| Severe R median | – | – | 101.652 | 101.752 |

Medians are over passing runs, so differing membership matters; full outcome counts above. Measured-envelope median of straight p95 is L 305.6 / R 308.7 mm/s. Nominal straight p95 is 311 mm/s for both; curve medians 76.4 / 76.0 mm/s. Max passing chassis-center-to-nearest-line-edge raster distance in the 282 matrix is 20 mm (4 mm/px provisional scale), not a sensor offset or a calibrated field measurement. No changed success threshold: 9 ordered waypoints, route events 1–8, six confirmed-crossing tones, allowed small-loop winding, geometric line/route envelopes, red-goal stop including 25 mm advance.

## Reproduce and export

```bash
python simulation/host/test_global_speed_suite.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/guarded.json --configs global_lr_guarded --workers 8
python simulation/host/test_global_speed_suite.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/unseen.json --configs lr_r_only_odo16_l80 global_lr_guarded --groups unseen
python simulation/host/emit_global_speed_candidate.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/candidate --config global_lr_guarded
```

The isolated export retains production calibration/menu/ports and required observer headers; standalone source compiled and linked against host SPIKE stubs. No target SDK compile, flash or physical test. Main remains unchanged. Local tests used OpenCV 4.10 C API bridge for raster distance/fill operations (Python cv2 module was unavailable), consistent with previous local runs. The 20-mm line, 4-mm/px raster scale, color response, motor behavior and disturbance magnitudes remain provisional. Next isolate the unseen L first crossing and R extra lap; improve actual small-circle tracking before larger speed increases.
