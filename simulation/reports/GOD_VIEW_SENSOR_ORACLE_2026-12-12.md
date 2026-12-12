# God-view path and line-sensor observability oracle — 2026-12-12

## Status

- Repository: `temesotejam/spike-rt-web-toolkit`
- Branch: `simulation`
- Workflow: Run #151
- Commit: `f90c63b49856c82067411636b4daf8ad74f3bc74`
- Artifact: `16607539253`
- Result: success
- Main: untouched

This is the first offline "god-view" oracle milestone. It is a geometric path-planning and sensor-observation study, not a robot-dynamics simulation and not a deployable controller.

## Method

The oracle reads the reconstructed full-course raster and the 12 existing fixture start/goal pairs. It plans a path over connected black and blue pixels using A* with three path-cost variants:

1. `centerline`: stronger preference for the interior of the marking.
2. `edge_tolerant`: weaker edge-clearance preference.
3. `blue_cautious`: stronger cost for travelling through blue pixels.

For each planned path, it generates five parallel sensor-row candidates at lateral offsets -4, -2, 0, +2, +4 px. At the provisional 4 mm/px scale, these are -16, -8, 0, +8, +16 mm. That produces 15 candidates per fixture and 180 candidate paths total.

The path represents the desired sensor row, not the chassis reference point. The chassis reference point is placed 35 mm behind the sensor row along the local tangent, matching the host model's forward sensor mounting. The virtual B/D sensors are then placed at +/-12 mm from the sensor-row center, using the existing 3x3 raster sample and per-port calibration values.

For every path sample, the oracle records:
- chassis reference position and sensor-row position,
- heading,
- left/right raw and normalized reflectance,
- difference `D=L-R` and sum `S=L+R`,
- discrete state (both white, both dark, left-dark/right-white, left-white/right-dark, transition),
- sensor state after +/-1 px lateral perturbation,
- local `|dD/dy|` and distance from classification thresholds.

The +/-1 px perturbation equals +/-4 mm under the current provisional raster scale. It is used as a local robustness probe, not as a claim about real-world sensor noise.

## Ranking metric

Candidates are ranked by a diagnostic score:

`80*robust_edge_fraction + 0.35*median_gradient + 0.60*p10_gradient + 0.40*median_threshold_margin - 30*BOTH_WHITE_fraction - 25*BOTH_DARK_fraction - 20*TRANSITION_fraction`

A robust edge sample means the base state is one-dark/one-white and remains the same state under both +/-1 px lateral perturbations. The metric deliberately rewards sensor readings that are easy to classify and remain classifiable after a small position error.

This score is only a ranking aid. It is not a mathematically validated optimality criterion and its weights must be calibrated against physical sensor noise and real robot motion.

## Selected sensor-friendly offsets

The following is the top-ranked geometric candidate per fixture. Offset is relative to the raster path centerline, positive toward the B-side normal.

| Fixture | Route cost | Selected offset | Robust edge fraction | Transition samples | BOTH_WHITE | Median `|dD/dy|` per px |
|---|---|---:|---:|---:|---:|---:|
| R_straight | centerline | -16 mm | 1.000 | 0 | 0 | 16.61 |
| R_outer_corner | centerline | -16 mm | 0.918 | 1 | 0 | 16.61 |
| R_large_curve | centerline | -8 mm | 0.824 | 2 | 0 | 16.61 |
| R_small_curve | centerline | -16 mm | 0.903 | 0 | 0 | 16.61 |
| R_outer_blue_junction | centerline | +16 mm | 0.773 | 2 | 1 | 16.57 |
| R_inner_blue_junction | blue_cautious | +8 mm | 0.484 | 27 | 1 | 12.75 |
| L_straight | centerline | -16 mm | 1.000 | 0 | 0 | 16.61 |
| L_outer_corner | centerline | +16 mm | 0.945 | 1 | 0 | 16.57 |
| L_large_curve | centerline | +8 mm | 0.818 | 1 | 0 | 16.57 |
| L_small_curve | centerline | -8 mm | 0.903 | 0 | 0 | 16.61 |
| L_outer_blue_junction | edge_tolerant | -8 mm | 0.764 | 4 | 0 | 16.61 |
| L_inner_blue_junction | blue_cautious | -8 mm | 0.394 | 29 | 1 | 13.39 |

## Main findings

1. A one-dark/one-white sensor pattern is geometrically achievable over most straight, corner, and curve fixtures. The best candidates often use a non-zero lateral offset rather than placing the sensor-pair midpoint directly over the marking centerline.
2. The selected offsets differ between left/right mirrored fixtures. The controller should therefore express the target in a body-relative signed convention (B-side/D-side), not hard-code one global image direction.
3. Inner-blue-junction sections remain the least observable. Their best candidates still have many TRANSITION samples and only about 39–48% robust edge samples under +/-1 px perturbation. This suggests that junction topology/color mixing, rather than a single global offset, will need special treatment.
4. The oracle uses known course geometry to select the route. The real controller will not have this map or oracle path at runtime; it must infer the target behavior from the sensor history and other permitted onboard measurements.
5. The 8–16 mm selected offsets are provisional image-to-mm conversions. They must not be transferred directly to hardware before the course scale, sensor spacing, and optical footprint are measured.

## Important limitations

- A* plans over a 2D raster, not a dynamic differential-drive model.
- The planned path has not yet been checked for wheel-speed, yaw-rate, acceleration, or curvature feasibility.
- Start/goal pairs remain fixture test conditions; the oracle is not yet a complete competition lap planner.
- Blue pixels are allowed in the planning graph with configurable cost. The oracle does not yet encode the competition's full semantic route rules.
- Sensor calibration values are the current host defaults. Real sensor noise, ambient light, sensor height, floor reflectance, and timing/latency are not modeled.
- The path ranking is based on static raster sampling. It does not prove that a real robot can maintain the selected offset.

## Next step

Convert the selected sensor-row paths into feasible chassis trajectories with bounded curvature, yaw rate, wheel speed, and acceleration. Then replay those trajectories through the same raster sensor model and add controlled noise/latency. Compare the ideal sensor traces with the actual firmware traces to derive a realistic target `D_ref` and its allowed range by course section.

Only after that should the oracle-derived target be transferred into the PID controller. Keep the current firmware baseline unchanged during this next study.


## Kinematic feasibility extension (Run #156)

The oracle now also estimates whether each candidate path can be followed within the current firmware's wheel-speed limits. It uses the checked-in firmware constants:

- wheel diameter: 88 mm
- wheel track: 144 mm
- nominal straight wheel command: 185 deg/s
- maximum wheel command: 225 deg/s

For each local path curvature, it computes the differential-drive inner/outer wheel speed factors and the maximum nominal-speed ratio that keeps both wheels at or below 225 deg/s. The CSV now includes local curvature, speed ratio cap, and estimated outer-wheel speed.

The route smoother and tangent window were widened to reduce pixel-grid curvature spikes before this estimate. The resulting best-candidate estimates are:

| Fixture | Minimum turn radius (approx.) | Minimum speed ratio |
|---|---:|---:|
| R_straight | 59 mm | 0.550 |
| R_outer_corner | 46 mm | 0.476 |
| R_large_curve | 67 mm | 0.586 |
| R_small_curve | 142 mm | 0.808 |
| R_outer_blue_junction | 109 mm | 0.733 |
| R_inner_blue_junction | 20 mm | 0.269 |
| L_straight | effectively straight | 1.000 |
| L_outer_corner | 65 mm | 0.578 |
| L_large_curve | 52 mm | 0.509 |
| L_small_curve | 52 mm | 0.510 |
| L_outer_blue_junction | 112 mm | 0.739 |
| L_inner_blue_junction | 33 mm | 0.384 |

These are approximate raster-path geometry estimates. They are not yet a dynamic simulation: acceleration, motor torque, wheel slip, controller delay, and path-tracking error are not included. The R_straight curvature estimate still contains raster/smoothing noise, so it should not be interpreted as a physical straight-line turn radius.

Run #156:
- Commit: `d28dac1822d0ac262ece62408743b162974f57c2`
- Workflow: success
- Artifact: `16608420596`

## Updated next step

Build a differential-drive ideal-motion replay on top of the selected oracle path:
1. generate a speed profile from curvature and wheel limits;
2. apply a bounded motor response model using the host plant's 110.773 ms motor time constant;
3. integrate wheel motion and chassis pose;
4. sample the B/D sensors at the resulting actual sensor positions;
5. compare ideal geometric readings with dynamically lagged readings.

This will reveal whether the sensor-friendly geometric offsets remain achievable once motor response and turning dynamics are included. Keep the firmware controller and PID gains unchanged during this study.


## Motor-lagged differential-drive replay (Run #163)

A feed-forward replay was added on top of each selected oracle path. It uses:
- the current host motor first-order time constant: 110.773 ms;
- wheel diameter 88 mm and track 144 mm;
- nominal straight wheel speeds of 185, 150, 120, and 100 deg/s;
- the same curvature-based wheel-speed cap (225 deg/s);
- virtual B/D sensor sampling at the dynamically integrated chassis pose.

This replay does not run the PID firmware. It converts the oracle path curvature into ideal wheel targets, applies motor lag, integrates the differential-drive motion, and then samples the sensors at the resulting actual pose.

### Aggregate speed comparison

| Nominal wheel speed | Mean chassis tracking error | Mean BOTH_WHITE fraction | Mean TRANSITION fraction |
|---:|---:|---:|---:|
| 185 deg/s | 5.56 px | 0.414 | 0.075 |
| 150 deg/s | 5.43 px | 0.421 | 0.070 |
| 120 deg/s | 5.38 px | 0.421 | 0.074 |
| 100 deg/s | 5.37 px | 0.430 | 0.073 |

Reducing nominal speed slightly reduces mean geometric tracking error, but it does not reduce the BOTH_WHITE fraction. On the large/small curve and outer-corner fixtures, BOTH_WHITE remains approximately 0.58–0.72 of samples. Straight fixtures remain almost fully observable.

### Interpretation

1. A path that looks sensor-friendly under static geometric sampling is not automatically sensor-friendly after motor lag and chassis motion are included.
2. Simply reducing speed from 185 to 100 deg/s is not enough to recover the desired one-dark/one-white pattern in curves. The remaining issue is likely a combination of path offset, curvature feed-forward, and how the robot reference point follows the sensor-row path.
3. Junctions are still difficult, but the larger BOTH_WHITE fractions in the ordinary curves/corners show that this is not exclusively a junction-color problem.
4. Do not copy the static oracle's selected lateral offsets into the firmware yet. They need to be re-ranked using the dynamic sensor traces.

Run #163:
- Commit: `6059ace3ce61abcc6ac18f7ebaa479c5a698d8e5`
- Workflow: success
- Artifact: `16608142096`

## Next step

Perform a joint dynamic search over all 15 geometric candidates per fixture (three route-cost variants × five lateral offsets) and the four tested nominal speeds. Rank candidates by:
- dynamically observed BOTH_WHITE/BOTH_DARK/TRANSITION fractions,
- one-dark/one-white stability under small lateral perturbations,
- chassis tracking error,
- required wheel-speed margin.

This will select a sensor-friendly trajectory that is also reachable under the motor response model, rather than selecting the path using static sensor values alone. Keep the real firmware controller unchanged until this search identifies stable targets.
