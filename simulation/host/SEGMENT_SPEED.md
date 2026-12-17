# Segment-aware acceleration for L/R competition (host trials)
2026-12-17. Baseline main firmware blob `06e78f6db31a361d09b05da5d617afb1474e05eb`. At user's request, speed may vary with course region. This is a simulation experiment, not a hardware firmware release.

## Strategy
The existing controller already reduces base speed with line-error magnitude, angular rate/estimated curvature, line-error derivative, ambiguous transitions, crossings, recovery, and goal handling. Preserve every one of those behaviours. Add common-mode, slew-limited straight acceleration on top of the proven `ref_temporal_safe` controller (calibration/temporal observer and initial corner re-reference). Do not use a global XY position or time from the simulator. Supplementary acceleration uses recent direct line evidence, an expected matched edge, low steering/error/error derivative, measured low yaw/curvature, and no blue, ambiguity, crossing, settling or recovery. Require 40 consecutive controller ticks before adding it. Increase supplementary motor speed at <=160 dps/s and remove immediately when evidence is lost. Existing base/boost remain unchanged; supplementary speed is limited to remaining headroom under 405 dps per wheel (the pre-existing envelope).

Use four landmark-relative windows, with continuous taper to zero before each bound:
- Initial straight: encoder distance 280–1350 mm, final 250 mm taper.
- After the first recognized corner: 280–650 mm from corner, final 180 mm taper.
- Final straight following the last recognized corner: 500–800 mm, final 180 mm taper.
- Final observed blue landmark: 150–520 mm after blue, final 180 mm taper.
The windows are conservative estimates from the provisional course/raster, not official course measurements. Existing crossing/event ordering, tone count, red goal stop and all strict tests stay exactly as before. Motor speed commands are not actual chassis speeds.

Screen 60, 100, 140 dps supplementary ceilings, with/without final-blue window and shared ambient/temporal anchor. Also test 10–30% scaling of both wheel commands in well-observed arcs (to preserve commanded curvature), and different speed limits on crossing events 1/7. No arc/cross acceleration variant showed consistent advantage; retain prior curve/crossing speed rules. A 140 dps supplemental candidate had strongest overall disturbance performance but one severe R start case completed an extra loop (lap 2.194, ordered error 540.524 mm) despite all 8 events/9 markers/red/tone success. **This is a failure**, not merely a slow pass.

## Preferred experimental candidate
`segment140_strict` latches the original, lower-speed schedule for the entire run if initial recovery is needed before 280 mm or the expected white-minus-black normalized contrast in the first 100 ms is below 50 points (0–100 scale). This is an observable contrast confidence rule, not a host start offset. Less strict 25-point / recovery-only guards did not fix the extra-loop case. The latch and supplementary ramp/tick state reset at run start. This threshold was selected after seeing the start-matrix failure; neither it nor the broader disturbance scale are calibrated real-world limits. Independent mixed verification is especially important. Repeated start/stop on actual hardware not tested.

## Results

| Strict test | Prior L | Prior R | Preferred L | Preferred R |
|---|---:|---:|---:|---:|
| Historical disagreement-order + subtle light (36 each) | 36/36 | 35/36 | 36/36 | 36/36 |
| Larger compound odometry + subtle light (36 each) | 30/36 | 36/36 | 34/36 | 36/36 |
| Severe R placement, six sensor calibration examples | — | 42/42 | — | 42/42 |
| Mixed initial placement, independent perturbations | 24/24 | 24/24 | 23/24 | 24/24 |

All successes satisfy strict ordered path, physical line envelope, single small-loop lap, confirmed sound events and red goal stop. One L regression in mixed case `mixed3_0` fails crossing 1; two stronger compound L cases also still fail. Retain candidate **only in simulation**, not main/hardware. A real closed-loop trial and further L robustness work are needed before promotion.

| Speed/time | Prior L | Preferred L | Prior R | Preferred R |
|---|---:|---:|---:|---:|
| Nominal traversal time (s) | 100.302 | 101.002 | 100.402 | 96.702 |
| Historical-disagreement-order successful-run median (s) | 102.952 | 102.102 | 99.302 | 98.252 |
| Same cases: median per-run straight 95th percentile (mm/s) | 173.05 | 247.35 | 274.1 | 306.9 |
| Same cases: median per-run curve median (mm/s) | 75.7 | 75.7 | 75.3 | 75.5 |

For paired successes in measured envelope, median new-minus-old completion time is -1.10 s L (36 matched), -0.50 s R (35 matched). Mixed paired-success median is 0 s on both routes. Faster straight travel is real in the simulated plant but the overall speed gain is still modest; L nominal becomes 0.7 s slower. The speed metrics are calculated only for evaluation from successive true host XY positions and heading: forward v >5 mm/s, straight |curvature|<0.6/m, curve >=2/m. Speed samples are not passed into controller. Never substitute wheel setpoint for actual body velocity. Course length/geometry and optical calibration remain provisional.

## Reproduce
Run from the simulation checkout using the main firmware app directory as input; use an environment with NumPy/OpenCV/Pillow and a C compiler. Script creates temporary firmware copies.
```sh
python simulation/host/test_segment_speed.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/speed_measured.json --mode measured_envelope --configs ref_temporal_safe segment140_strict
python simulation/host/test_segment_speed.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/speed_subtle.json --mode subtle --configs ref_temporal_safe segment140_strict
python simulation/host/test_segment_speed.py --start --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/speed_start.json --mode holdout --configs ref_temporal_safe segment140_strict --routes right_route
python simulation/host/test_segment_speed.py --start --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/speed_mixed.json --mode mixed_verify --configs ref_temporal_safe segment140_strict --routes left_route right_route
python simulation/host/test_segment_speed.py --nominal --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/speed_nominal.json --mode tune --configs ref_temporal_safe segment140_strict
```
Summary including individual failures, paired time deltas and intermediate candidates: `segment_speed_20261217.json`. Previous baseline disturbance/start results reused for unchanged test cases; nominal/measured rerun in this experiment. Threshold selection used the severe start cases, and the mixed test is a separate regression matrix, not a hardware performance estimate.
