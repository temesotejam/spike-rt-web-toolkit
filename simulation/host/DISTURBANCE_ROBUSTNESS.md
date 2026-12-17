# Disturbance robustness and historical internal-sensor disagreement
2026-12-17, SPIKE L/R competition. Simulation only; base main firmware blob `06e78f6db31a361d09b05da5d617afb1474e05eb`, previous candidate `ref_temporal_safe`. No main modification.

## Actual historical data
Retrieve ten 2026-12-10 pasted text/CSV exports from the project owner's Library; deduplicate identical numerical CSV records (nine unique runs, 7605 samples), all IMU-valid/bias-valid flags logged. Run duration 74.2–91.0 s, reported encoder distance 7.216–7.358 m. Unwrap both heading sources and subtract their first samples; substitute each heading source into the *same* signed encoder-distance increments to compare two dead-reckoned endpoints. Data and method in `real_odometry_disagreement_20261210.json` and `analyze_real_odometry_disagreement.py`, no raw user logs committed.
- End yaw disagreement absolute: 3.4–25.9 deg, median 11.0 deg; max instantaneous disagreement 26.6 deg.
- Endpoint separation: 105.37–851.01 mm, median 342.86 mm. Maximum any-time separation 852.06 mm.
- Worst 25.9 deg over 7.337 m (~3.53 deg/m). Both signs occur. Neither IMU nor encoder is ground truth. In particular no externally measured travel length or trajectory is provided; do not report these as absolute wheel error, gyro drift, or physical localization error.
- Exploratory regressions of 1 s yaw increments against encoder yaw, encoder distance and time yield variable coefficients/signs between runs; a single leave-one-run-out correction does not consistently improve disagreement. Keep local references, not a fixed inferred wheel trim.

## Host-only perturbations
Preserve historical defaults. Host may now impose post-calibration RGB gain/offset, differential B/D offsets, channel tint, 100 Hz flicker and seeded noise over configurable time/ramp windows. Apply after optical response, before returned RGB/reflectance, clamp to sensor range. Also add physical track scale and transient per-wheel slip; encoder readings are unchanged by physical slip/scale, gyro observes true simulated rotation. End host truth reports actual and encoder accumulated travel/yaw separately. No truth or test time is provided to controller.
- User clarification: room-light change is not clearly visible to the human eye. Primary trials use small raw sensor offsets (typically +/-1–4 points on 0–100 scale), gain changes 2–6%, mild differential/tint/noise. These are hypothetical **sensor-output** changes, not measured illumination or lux. Large shadow and +/-12 point tests are explicitly stress only.
- `measured_envelope`: wheel factors +/-0.45% oppositely or gyro drift +/-0.30 deg/s (or smaller combinations) independently approximate the observed order of heading-source discrepancy. Six reported calibration endpoint pairs, six small disturbance cases per pair and course. Not a fitted identification; both common distance scale and separate sensor bias require external measurement.
- `subtle`: small light variation but larger wheel/track and transient-slip perturbations, intentionally more challenging than the measured heading-disagreement envelope.
- Under common wheel scale +/-3%, host true distance ~10.5 m and encoder distance differed ~305–324 mm; differential 1.5% per wheel gives ~125 deg encoder yaw disagreement in a successful full traversal. These are stress assumptions, not device measurements.

## A/B outcomes, strict unchanged route criteria
Ordered 9 markers, one small-loop lap, 8 route events, six correctly associated crossing tones, red stop and physical-line raster envelope.
| Matrix | Previous ref_temporal_safe | Shared light correction (shared_fast) | Recent direct anchor (shared_anchor) |
|---|---:|---:|---:|
| Broad screen incl large shadow, L/R | 47/52 | 51/52 | Not full screen |
| Measured-scale envelope, L | 36/36 | 36/36 | 36/36 |
| Measured-scale envelope, R | 35/36 | 35/36 | 36/36 |
| Small lighting + stronger plant disturbance, L | 30/36 | 30/36 | 31/36 |
| Small lighting + stronger plant disturbance, R | 36/36 | 36/36 | 34/36 |
| Previously severe initial-placement matrix R | 42/42 | not rerun | 42/42 |

Shared fast correction uses coherent same-direction black and white residuals on an achromatic visible edge, bounded affine transform, 30 ms confirmation and 150 ms adjustment; updates four endpoints together instead of learning a false edge. No improvement to success rate on subtle lighting matrix; larger shadow is better. Color-freeze-alone, constant IMU weights 0.30/0.70/0.85, source-edge event-6 stronger steering, and blanket disabling distance observer at gyro/encoder disagreement did not improve overall robustness. Keep as rejected alternatives.

Recent anchor trial requires 12 consecutive directly valid local observations, resets anchor on invalid/conflicting temporal history or new run, rejects temporal-only feedback if last strong anchor >250 ms / 35 mm old. In tune and measured envelope this effectively suppressed all borrowed temporal ticks, so the 72/72 result demonstrates benefit of withholding unreliable extrapolation, not evidence of successful odometry-based correction. A three-tick variant allows borrowing but has not passed comprehensive testing. Broader compound L/R matrix shows regression 66/72 to 65/72, despite measured envelope improving 71/72 to 72/72. **Do not promote to main.** The isolated failed bright-calibration case (small illumination change + 0.30 dps gyro drift) passes either perturbation alone and fails both with previous/shared-fast; specific interaction, not a single source fault. No scoring thresholds relaxed.

## Implementation plan from real data
1. Do not steer from a global dead-reckoned X/Y coordinate. Use continuous color-sensor feedback, fused relative turns, recent local history, physical crossing/blue/black transition confirmations. Already-qualified events provide local references for distance gates (current 220/240 mm windows) instead of accumulating from the course start. Keep time/travel/recovery bounds; never skip an event just because its predicted global coordinate was reached.
2. Estimate/record uncertainty as elapsed distance/time since last reliable observation plus gyro/encoder disagreement. Use no temporal-only steering when recent direct evidence is missing. Prefer direct feedback and limited recovery; stop with diagnostic if bounded reacquisition fails. Need further tests to handle wrong-stage geometry before blindly following another stripe.
3. Calibrate wheel rolling scale with actual measured straight distance (repeat ~1–2 m), both directions and repeated speeds; effective track with measured rotation (e.g. physically marked 90/360 deg) and settled gyro bias. Estimate left/right scale separately with independent heading reference. Common wheel scale cannot be determined from two encoders plus yaw alone. Do not fit one global correction to disagreeing internal sources.
4. At site, remeasure white/black and sensor sweep with actual mounting, same visually similar illumination; repeat several placements and conditions to identify time-varying RGB offset/gain/noise. Shield sensors if feasible; no assumption that human perception equals raw sensor output. Retain achromatic confidence checks to avoid biasing blue/red detection.
5. For real validation record encoder X/Y/distance, gyro yaw, fused yaw, normalized and raw RGB, calibration references, route event/confirmation, uncertainty and physical measured start/end or overhead video. Validate target SDK and hardware before flash/publishing.

## Reproduce
```sh
python simulation/host/analyze_real_odometry_disagreement.py /path/to/authorized/logs output/real_odometry.json
python simulation/host/test_disturbance_robustness.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/disturbance.json --mode measured_envelope --configs ref_temporal_safe shared_fast shared_anchor
python simulation/host/test_disturbance_robustness.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/subtle.json --mode subtle --configs ref_temporal_safe shared_fast shared_anchor
```
All newly changed controller variants are isolated source-patching host trials, not flashed firmware.
