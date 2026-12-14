# Ordered competition route and sensor-observability study — 2026-12-12

## Status

- Repository: `temesotejam/spike-rt-web-toolkit`
- Branch: `simulation`
- Latest validation: Actions #180
- Commit: `e6f04da0933ba613dacdf84605c5987f38c6c138`
- Artifact: `16610660462`
- Result: workflow success
- `main`: unchanged
- Firmware PID, calibration and motor parameters: unchanged

## 1. Route topology is now fixed

The approved route illustration was transcribed into `simulation/competition_route_waypoints.json`. The route builder connects each consecutive waypoint in the declared order:

`1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 8 -> 9`

The two mirrored route variants are stored as `left_route` and `right_route`. Each leg is planned separately between consecutive ordered anchors; the planner is no longer allowed to choose an unconstrained start-to-goal shortcut across the course.

The route generator writes:
- `ordered_route/competition_ordered_route.png`
- `ordered_route/competition_ordered_route.json`
- one ordered route CSV per mirrored route

The anchor coordinates were transcribed from the route image approved by the user. Raster snapping is reported per anchor. The resulting polyline is a geometric reference, not yet a robot-dynamics trajectory.

## 2. Sensor sweep on the fixed route

For each mirrored route, the virtual sensor pair was evaluated at lateral chassis offsets -2, -1, 0, +1, +2 px. The route itself was not changed.

Fixed assumptions:
- provisional scale: 4 mm/px
- sensor center spacing: 24 mm
- sensor forward offset: 35 mm
- raster footprint: 3x3 px
- existing B/D black-white calibration values
- lateral perturbation test: +/-1 px

The score rewards a stable one-dark/one-white state and useful sensitivity of `D=L-R`, while penalizing BOTH_WHITE, BOTH_DARK and TRANSITION. This is a diagnostic ranking, not a validated optimal-control objective.

## 3. Important correction: firmware controls S, not D

A source review of the current firmware shows that the normal edge-following error is:

`error = sign * ((normalized_left + normalized_right) - 100) * 0.5`

Therefore:
- `S=L+R` is the current firmware's edge-following control signal.
- Its current target is `S_ref=100`, corresponding to one sensor being dark and the other white.
- `D=L-R` is useful as an additional observation/position-sensitivity metric, but it is not the current PID setpoint.

The section-target generator was corrected accordingly. It no longer labels `D` as the firmware reference. It reports:
- selected lateral offset,
- observed median `S`,
- fixed firmware target `S_ref=100`,
- implied median firmware edge error `(S-100)/2`,
- `D` observation and local `|dD/dy|` sensitivity.

No firmware control logic was changed.

## 4. Section-wise sensor-friendly offset results

The dynamic-programming selector chooses an offset for each numbered leg and penalizes abrupt changes between adjacent legs. The selected offsets for the current raster model are:

| Leg | Left route offset | Right route offset |
|---|---:|---:|
| 1->2 | +2 px | -2 px |
| 2->3 | +2 px | -2 px |
| 3->4 | +2 px | -2 px |
| 4->5 | +2 px | -2 px |
| 5->6 | -2 px | +2 px |
| 6->7 | -2 px | +2 px |
| 7->8 | -2 px | +2 px |
| 8->9 | -2 px | -2 px |

At the provisional 4 mm/px scale, 2 px corresponds to 8 mm. These are image-model offsets only and must not be copied directly into the physical robot configuration.

Selected candidate sensor-state robustness (unchanged under both +/-1 px perturbations) varies by section:
- straight legs are generally about 0.81–0.92;
- outer loop/connector legs are generally about 0.40–0.70;
- the lowest values occur around the 4->5 and 6->7 loop transitions.

This indicates that a single fixed lateral offset is not equally observable across all parts of the course. The inner-loop transitions remain the most difficult areas.

The selected median `S` values are mostly near 100, with some curve/connector legs higher (about 109–121). The current fixed firmware target of 100 is therefore a reasonable baseline to test, but the elevated sections need dynamic validation before any setpoint change is considered.

## 5. Visual outputs

- `route_sensor_oracle/competition_route_sensor_oracle.png`: sensor-state visualization along the fixed route.
- `route_section_targets/competition_route_sectionwise_targets.png`: selected lateral offset by numbered leg.
- `route_section_targets/competition_route_S_ref_schedule.png`: implied firmware edge error by leg.

## 6. Limitations

1. The two route variants are geometric paths from the approved illustration, not yet verified as dynamically reachable.
2. The image-to-mm scale, sensor FOV, mounting geometry and raster sampling footprint remain provisional.
3. The score's +/-1 px perturbation is a geometric robustness probe, not a calibrated physical noise model.
4. The current route sensor oracle samples static raster values. It does not run the firmware controller or include motor lag, acceleration, wheel slip or sensor timing.
5. The current firmware's `S=L+R` error and `S_ref=100` were identified from source; this study does not establish whether that controller can follow the ordered route continuously.

## 7. Next step

Run the unchanged firmware in the host plant from route marker 1 toward marker 9, with the correct left/right boundary mode, and record the full trajectory and sensor traces. Compare actual `S`, `D`, state classification and path deviation against the fixed ordered route and section-wise sensor oracle. This is the first meaningful closed-loop validation of the approved competition route.

Do not change PID gains, sensor spacing, calibration or firmware setpoints until this full-route feedback test identifies a specific failure.


## Route correction — 2026-12-14 (Actions #232)

The prior route interpretation was incorrect. The user re-supplied the authoritative R-course diagram. The waypoint definition has now been replaced to match that diagram:

- Marker order is `1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 8 -> 9`.
- Marker 4 is at the top of the large loop.
- The path approaches the small loop at its rightmost junction.
- Marker 5 is at the bottom of the SMALL loop.
- The path continues around the small loop to marker 6 at its top.
- It completes the small-loop circuit by returning to the same rightmost junction.
- It exits along the lower-left arc of the large loop toward marker 7.
- The large loop is not fully circumnavigated.
- The left course is the mirrored counterpart of the R-course.

This corrects the previous erroneous interpretation that placed marker 5 at the bottom of the large loop. The route builder now validates the numbered marker sequence and explicitly checks that marker 5 is `small_loop_bottom` and marker 6 is `small_loop_top`.

Actions #232 successfully regenerated the ordered route image and completed the workflow. The geometry artifact visually matches the supplied R-course topology. The path builder still uses A* only between densely specified consecutive anchors on the skeletonized line raster; it is not a free global route search. The resulting route image should be treated as the current geometric reconstruction, while physical scale, exact path centerline and closed-loop tracking remain to be validated.

The earlier sensor-offset scores and full-route claims from the incorrect route definition must not be treated as competition-course results. Re-run sensor optimization only against this corrected route.


## 8. Small-loop exit arrow and path continuity correction — 2026-12-14

The user reported a detached-looking direction arrow at the small-loop exit. Inspection of the generated route CSV showed that the exit-to-marker-7 leg was split at an intermediate waypoint near the lower large-loop boundary. The next A* leg selected a neighboring branch and briefly reversed along the previous segment.

Corrections on the `simulation` branch:
- Removed the ambiguous intermediate waypoint between the small-loop exit junction and marker 7, making the exit-to-7 connection one continuous ordered leg.
- Replaced isolated filled arrow triangles with connected arrow strokes drawn directly over the route polyline.
- Suppressed direction arrows within 48 px of the small-loop junctions and markers 5, 6, and 7.
- Kept the route topology fixed: 4 -> small-loop entry -> 5 (small-loop bottom) -> 6 (small-loop top) -> small-loop exit -> 7.

Validation:
- GitHub Actions #247 completed successfully.
- Route builder, truth-pose tracker, sensor oracle, section-target evaluation, dynamic offset comparison, and firmware host compile check all completed.
- On the R/right route, the exit-junction-to-marker-7 CSV segment contains 194 samples over about 192.9 px and has zero adjacent-step reversals. The route proceeds from the junction toward marker 7 without the previous local backtrack.
- The generated overview and junction zoom were visually inspected.
- This validates route geometry generation and its output, not yet physical robot tracking or competition completion.

`main` and the physical firmware remain unchanged.
