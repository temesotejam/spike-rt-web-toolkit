# L/R stability and speed, wider straight zones and course-specific confidence
2026-12-17. Simulation-only continuation from `segment140_strict`. Main firmware blob `06e78f6db31a361d09b05da5d617afb1474e05eb` remains the immutable input. No hardware flash or main change. The strict harness, course, ordered marker count, crossing tone checks, lap limit, line distance limit and red stop are unchanged.

## Findings and implementation
- Failed L event 1 runs were inspected at the actual trace/log timestamps: the robot entered the crossing with the old edge disappearing, then ran into the existing line-loss gap bound. Stronger early bias (45 dps) or an 80-degree anticipatory trigger fixed two of three targeted failures, but not the later fifth crossing. Neither is included in the selected candidate.
- Geometric **offline** examination of nominal traces showed initial bend entry at roughly 2.2 m from launch and second bend entry around 3.95 m along the full route; the first corner is recognized around 2.5–2.6 m. Previous supplementary straight windows ended at 1350 and 650 mm relative to launch/first corner: substantial unused straight margin. Expand to **1900 mm** and **1100 mm**, taper acceleration in final **350 mm** and **300 mm** respectively. Retain the existing 280 mm start gate, direct optical evidence, 40-tick confirmation, low tracking error/turn rate and all crossing/recovery restrictions. This uses only encoder travel in known state, not host coordinates. These distances are based on the provisional raster, not certified competition measurements.
- Increase supplementary common-mode demand from 140 to 220 motor degrees/s, ramp from 160 to 200 degrees/s²; retain the original **405 dps per-wheel full command ceiling**. Wider/higher straight speed candidates with 450/480 dps ceiling also tested, but no need to raise cap in selected configuration.
- Curvature-preserving arcs: scale both positive wheel commands together, 30% maximum, leaving original steering saturation and MAX_WHEEL_SPEED=225 dps cap for that increment. Require expected optical contrast, no ambiguity/blue/crossing/recovery and low derivative; a 30-tick qualification and ramp prevent instant acceleration. The chosen scope is R-only, after the second black edge acquisition until first blue and after first blue until second blue (not the outer final corner). Disable supplementary arc speed when launch is uncertain. Actual mean curved-segment speed does not equal the 30% command scaling; the boost operates only intermittently.
- Confidence is course-specific. L needs a stronger initial normalized white-minus-black contrast (80 points on 0–100 scale during the first 100 ms); otherwise preserve the older conservative schedule. R retains 50 points and adds a gyro/encoder disagreement latch: abs filtered signed rate residual >1.6 dps or abs wrapped heading difference >16 degrees for 40 consecutive valid-gyro control ticks triggers conservative speed for the rest of the run. The 0.25 s filter and 40-tick gate reduce sensitivity to a single sample. Do not interpret these as measured physical error or verified sensor tolerances; they were selected from simulation and need hardware revalidation. If the gyro becomes unavailable, the disagreement guard cannot establish confidence; the existing encoder fallback/direct optical gates remain active. No blind arc acceleration or extension of recovery bounds is introduced.
- Changing T6 trigger from 220 to 230/240 mm fixed the L event 6 failure in targeted and subtle conditions but degraded the measured-envelope pass count (33/36 and 34/36 respectively); reject this adjustment. Stronger late crossing bias alone did not fix it. Retain the original crossing geometry/confirmation.

## Independent compounded uncertainty
A new matrix combines six historical calibration endpoint pairs, four initial placements (relative lateral ±3 or ±6 mm, heading ±2 or ±4 degrees, forward -4–0 mm), optical sigma 3.1–4.0 mm, sensor spacing 23–25 mm, lead 33–37 mm, motor time constant 0.101–0.121 s, subtle post-calibration offsets 1–3 points / gain 1.5–4.5%, mild channel asymmetry/tint/flicker/noise, opposite wheel factors ±0.45% or ±1%, effective track scale ±1%, and gyro drift ±0.15/0.30 dps. These are deliberately compound hypotheses, not empirical fitted sensor distributions. Seed 1493+19*i+j. No host truth is passed to controller.
- Previous candidate 47/48. Wider straight alone 45/48, including two **extra laps despite reaching red** (invalid). R arc/uncertainty guard and L higher launch contrast were tuned after observing the new failures. The resulting improvement on this matrix is a regression check, not an untouched statistical holdout. Other prior matrices are also rerun. An independently measured physical route or further unseen conditions are still needed for promotion.
- Stronger yaw guard on both courses regressed L (29/36 subtle conditions); use R-only. At L 75-point launch contrast the newly observed extra lap remained; 80-point rule passed 24/24 new L tests. This is a threshold study, not a guarantee.

## Selected experiment: `lr_r_only_odo16_l80`

| Strict regression matrix | Previous L | Previous R | Selected L | Selected R |
|---|---:|---:|---:|---:|
| Historical disagreement-order + subtle light | 36/36 | 36/36 | 36/36 | 36/36 |
| Larger compound odometry + subtle light | 34/36 | 36/36 | 35/36 | 36/36 |
| Mixed initial placement/geometry/motor/odometry | 23/24 | 24/24 | 24/24 | 24/24 |
| Severe R placement | — | 42/42 | — | 42/42 |
| New fresh combined matrix, rerun after threshold selection | 24/24 | 23/24 | 24/24 | 23/24 |
| **Total case runs (not independent statistical samples)** | | **278/282** | | **280/282** |

Same cases, same strict scoring. The remaining L `subtle0_0` fails physical crossing 6 with the original time bound; R `fresh_combo1_2` fails bounded line reacquisition before the first route event. Previous fresh R failure was a different case; total count did not improve in the new matrix. No extra laps passed. The L threshold makes mixed initial placement more conservative; successful-run median there is slightly slower even though all cases now complete.

| Timing / speed | Previous L | Selected L | Previous R | Selected R |
|---|---:|---:|---:|---:|
| Nominal completion time, s | 101.002 | 96.002 | 96.702 | 94.502 |
| Historical disagreement-order median success time, s | 102.102 | 98.252 | 98.252 | 95.302 |
| Same matrix paired-success median delta, s | — | -3.70 | — | -3.45 |
| Same matrix median straight p95 chassis speed, mm/s | 247.35 | 305.20 | 306.90 | 308.75 |
| Same matrix median curve chassis speed, mm/s | 75.70 | 75.70 | 75.50 | 75.30 |
| Same matrix median seconds at >=200 mm/s | 5.15 | 7.40 | 5.70 | 7.60 |
| New fresh matrix median successful time, s | 102.302 | 101.502 | 100.002 | 98.802 |

All values are simulator results with provisional geometry/optical model and modeled actuator response. Actual chassis velocity is obtained from true host XY displacement only for evaluation. Neither host pose nor perturbation labels enter firmware. No independent real-world calibration or runtime tests on the target SPIKE hardware yet. The new candidate is preferred for further simulation and hardware validation, **not approved for main**. Investigate crossing-6 geometry and early R loss under strong combined wheel/gyro error rather than increasing blind distance/time bounds.

## Reproduce
Use the main firmware app directory as input, within the simulation checkout. No files in main are edited.
```sh
python simulation/host/test_lr_speed_stability.py --nominal --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/nominal.json --mode tune --configs segment140_strict lr_r_only_odo16_l80
python simulation/host/test_lr_speed_stability.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/measured.json --mode measured_envelope --configs segment140_strict lr_r_only_odo16_l80
python simulation/host/test_lr_speed_stability.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/subtle.json --mode subtle --configs segment140_strict lr_r_only_odo16_l80
python simulation/host/test_lr_speed_stability.py --start --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/mixed.json --mode mixed_verify --configs segment140_strict lr_r_only_odo16_l80 --routes left_route right_route
python simulation/host/test_lr_speed_stability.py --start --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/start.json --mode holdout --configs segment140_strict lr_r_only_odo16_l80 --routes right_route
python simulation/host/test_lr_speed_stability.py --fresh --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/fresh.json --mode mixed_verify --configs segment140_strict lr_r_only_odo16_l80 --routes left_route right_route
```
`--focus` and `--latefocus` are L-only targeted exploratory matrices (use `--routes left_route`); all trial configurations and rejected ideas are kept in the test script. Summary `lr_speed_stability_20261217.json` records successful speed statistics, individual failures, and fresh input parameters. Previous fixed regression results are reused for the unchanged baseline; fresh and nominal baselines are rerun.
