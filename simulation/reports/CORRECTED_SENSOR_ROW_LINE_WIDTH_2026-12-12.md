# Corrected sensor-row geometry and line-width analysis

- Date: 2026-12-12
- Branch: `simulation`
- Workflow: Run #98
- Commit: `e6c090c3f0da090b62cd25b75d05458b9a7297a4`
- Artifact: `16602444302`
- Result: workflow success; all existing host firmware simulation steps passed.
- Scope: provisional raster and host-plant analysis, not physical SPIKE sensor validation.

## Important correction to the previous analysis

The earlier trajectory-based section analysis sampled the two virtual sensors at lateral offsets from the robot trajectory point, but omitted the sensor's forward displacement.

The current `host_spike.c` places the color sensors 35 mm ahead of the robot reference point. The analysis now applies this same 35 mm forward offset along the local trajectory tangent before sampling the left/right sensors and the cross-section profile.

Therefore, the prior section classifications and nearest-black sensor distances from Runs #86/#88 should be treated as superseded. The robot-center-to-black distance remains useful as a chassis-path diagnostic, but sensor response must be sampled at the forward sensor row.

## Raster black-line width

Using the corrected forward sensor row, the 36 local trajectory sections were inspected at the 24 mm baseline and 3x3-pixel footprint.

- Sections with a nearby black run: 31/36
- Median black-run width: 5.0 px
- Mean black-run width: 4.94 px
- Observed black-run width range: 4.0–9.5 px
- Five sections had no black run within the +/-20 px profile: four profiles intersected blue/red regions, and one was outside the black line.

At the provisional 4 mm/px scale, the median width corresponds to about 20 mm. This is only a raster-derived estimate: the 4 mm/px scale has not been calibrated against physical course dimensions.

The sections with no black run were:
- `R_large_curve_p50`: blue region in the sampled cross-section.
- `R_outer_blue_junction_p25` and `p50`: blue region.
- `R_outer_blue_junction_p75`: no non-white pixels in the profile; the trajectory has departed from the course marking.
- `L_outer_blue_junction_p75`: red regions on both sides of the profile.

This indicates that not every fixture trajectory point represents a valid black-line tracking condition. In particular, junction/curve samples must be classified by the actual raster color beneath the forward sensor row before interpreting them as sensor-FOV failures.

## Corrected BOTH_WHITE counts at zero lateral offset

Counts are out of 36 local sections, with 3x3 sampling:

| Sensor spacing | BOTH_WHITE | BOTH_DARK | TRANSITION |
|---:|---:|---:|---:|
| 20 mm | 8 | 1 | 7 |
| 24 mm | 6 | 0 | 6 |

Footprint sensitivity:

| Spacing | Footprint | BOTH_WHITE | BOTH_DARK | TRANSITION |
|---:|---:|---:|---:|---:|
| 20 mm | 1x1 | 14 | 1 | 0 |
| 20 mm | 3x3 | 8 | 1 | 7 |
| 20 mm | 5x5 | 6 | 0 | 16 |
| 24 mm | 1x1 | 11 | 0 | 0 |
| 24 mm | 3x3 | 6 | 0 | 6 |
| 24 mm | 5x5 | 3 | 0 | 11 |

The larger raster footprint reduces BOTH_WHITE classifications in this test but increases TRANSITION classifications. This is a tradeoff, not proof that a larger physical optical footprint is preferable. The actual SPIKE sensor optical footprint is not established by the pixel footprint in this host model.

## Engineering interpretation

1. The 35 mm forward offset is essential. Omitting it sampled the wrong part of the course and could lead to incorrect conclusions about the optical footprint.
2. The corrected line-width estimate is typically about 5 px in the raster, with local variations around curves and intersections.
3. Several apparent sensor blind spots are actually caused by the simulated sensor row intersecting blue/red markings or by the robot path already leaving the black line. Those cases must not be used to tune black-line sensor geometry.
4. A 5x5 pixel footprint appears to reduce BOTH_WHITE at zero offset in this synthetic model, but increases ambiguous TRANSITION states. It should remain an experiment, not become the default.
5. Do not change firmware thresholds or PID gains based on this analysis.

## Next experiment

Filter the 36 local sections to those where the corrected sensor-row cross-section actually intersects a black run. Compare 1x1/3x3/5x5 response curves only on those valid black-line sections, and report separately:
- true black-line sections,
- blue/red junction sections,
- off-course sections.

Then perform a controlled full-course A/B with the current 24 mm baseline and only the sampling-footprint model changed. Keep the physical sensor geometry and firmware untouched.


## Full-course footprint A/B experiment (Run #106)

The host raster adapter was extended with a configurable odd square footprint. The same compiled firmware binary was run through all 12 fixtures under three host-only configurations:

| Configuration | Checkpoints | LINE_LOST | Interpretation |
|---|---:|---:|---|
| 24 mm / 3x3 px | 8/12 | 2 | Baseline |
| 20 mm / 3x3 px | 8/12 | 2 | Spacing change alone did not improve checkpoint count |
| 24 mm / 5x5 px | 8/12 | 3 | Larger footprint increased LINE_LOST |

The 5x5 footprint reduced BOTH_WHITE classifications at zero offset in the local raster cross-section analysis, but the full-course test did not improve. It introduced an additional LINE_LOST in the inner blue-junction/curve fixtures. The checkpoint count stayed at 8/12.

This is an important counterexample: reducing a local BOTH_WHITE condition does not necessarily improve closed-loop tracking. A larger footprint smooths the sensor signal but also broadens the spatial area contributing to each reading, which can blend neighboring markings and reduce edge contrast. In the present model, this appears to make some junction/curve behavior worse.

### Decision

- Keep 24 mm / 3x3 px as the host baseline.
- Do not adopt 20 mm spacing; it did not improve full-course results.
- Do not adopt 5x5 footprint; it increased LINE_LOST from 2 to 3.
- Keep all three configurations available for controlled experiments.
- Do not transfer these pixel footprints directly to the physical SPIKE sensor or change firmware thresholds/gains.

Run #106:
- Commit: `c9d8cb0f620cbe587413e5e0a51ac22d4434007e`
- Workflow: success
- Artifact: `16603780538`

## Next development priority

The evidence now points away from changing sensor spacing/footprint as the next improvement. The remaining failures are concentrated in curve/junction behavior and recovery. The next step should inspect the actual failed trajectories and logs to determine whether the robot leaves the black line before the sensor state changes, or whether the recovery logic chooses a wrong direction. Keep sensor geometry fixed at the 24 mm / 3x3 baseline while isolating that control/recovery issue.


## BOTH_DARK handling correction (Run #115)

The user requirement is that BOTH_WHITE means the line is absent, while BOTH_DARK alone must not be used to declare line loss. The firmware previously included BOTH_DARK in `boundary_lost`, which could start the full recovery state.

The simulation-branch firmware now treats BOTH_DARK as an ambiguous wide-stripe/coverage state:

- It is excluded from the `boundary_lost` predicate.
- It does not increment the line-loss confirmation counter.
- It retains the last reliable signed steering error.
- It uses the existing reduced-speed cap (`LINE_BOTH_DARK_MAX_SPEED`) even when not in recovery.
- BOTH_WHITE and persistent low-contrast TRANSITION still use the existing line-loss confirmation/recovery logic.

Two source-level regression tests were added for the above behavior. The CI test suite passes.

### Full-course regression

| Configuration | Checkpoints | LINE_LOST |
|---|---:|---:|
| 24 mm / 3x3 px | 8/12 | 2 |
| 20 mm / 3x3 px | 7/12 | 3 |
| 24 mm / 5x5 px | 7/12 | 3 |

The 24 mm / 3x3 baseline returned to its previous 8/12 checkpoint result after adding the reduced-speed cap for BOTH_DARK. The 20 mm and 5x5 variants remain worse in this test. Keep 24 mm / 3x3 as the host baseline.

Run #115:
- Commit: `6af092e954eb630e0c1f9198dcf04eb57a3dc6c1`
- Workflow: success
- Artifact: `16604480300`

This is still host simulation only. It does not establish real SPIKE sensor behavior. The firmware change is on `simulation`; `main` remains untouched.
