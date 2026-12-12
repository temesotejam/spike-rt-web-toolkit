# Trajectory-based 2D course sensor response analysis

- Date: 2026-12-12
- Branch: `simulation`
- Workflow: Run #86
- Commit: `66190714a5f3423eb194931f64a39737a6b2a5ca`
- Artifact: `16603095976`
- Result: workflow success; sensor section analysis and existing firmware simulation all passed.
- Scope: provisional raster/host simulation only, not physical sensor validation.

## Why this analysis was changed

The first 2D section prototype used the straight chord from each fixture's start to checkpoint. That is not a valid local tangent for curved paths and put some sample centers away from the actual course line. Those results were discarded.

The corrected analysis uses the 24 mm baseline host trajectory CSVs produced by the existing firmware simulation. For each of 12 fixtures it samples three points (25%, 50%, 75%) and calculates a local tangent from nearby trajectory points. This creates 36 local cross-sections. Each section is evaluated at:

- Sensor center spacing: 20 mm and 24 mm
- Square raster footprint: 1x1, 3x3, 5x5 pixels
- Lateral offset: -48 to +48 mm
- Firmware normalization: existing per-sensor black/white calibration
- Firmware state thresholds: dark <=45, white >=70

## State at zero lateral offset

The following table counts the 36 local trajectory sections at offset 0 mm.

| Spacing | Footprint | Left dark / right white | Left white / right dark | Transition | Both white | Both dark |
|---:|---:|---:|---:|---:|---:|---:|
| 20 mm | 1x1 | 6 | 22 | 0 | 7 | 1 |
| 20 mm | 3x3 | 4 | 19 | 12 | 1 | 0 |
| 20 mm | 5x5 | 4 | 15 | 16 | 1 | 0 |
| 24 mm | 1x1 | 1 | 22 | 0 | 12 | 1 |
| 24 mm | 3x3 | 1 | 21 | 11 | 3 | 0 |
| 24 mm | 5x5 | 1 | 17 | 16 | 2 | 0 |

## Interpretation

1. At the central path offset, 20 mm spacing has fewer BOTH_WHITE classifications than 24 mm spacing for every tested footprint. With the 3x3 footprint, BOTH_WHITE occurs in 1/36 sections at 20 mm versus 3/36 at 24 mm.
2. This is not enough to choose 20 mm. The candidate trajectories themselves were generated with the 24 mm baseline plant model, so the cross-sections are a diagnostic of the current simulated paths, not an independent performance test.
3. At 1x1 sampling, many sections are classified as a hard edge or BOTH_WHITE with no transition state. This is a consequence of the coarse raster sample and should not be interpreted as physical sensor behavior.
4. Larger footprints increase the number of TRANSITION classifications and reduce BOTH_WHITE at offset 0. However, the 3x3 and 5x5 results are similar, and neither footprint has been measured on the actual SPIKE hardware.
5. The outer corner and large-curve sections now have local headings that change along the trajectory, unlike the discarded chord-based prototype. This confirms that sampling follows the simulated local path direction.

## Limitations and next experiment

- The 24 mm baseline trajectory is a host-model result; its path may itself deviate from the intended line.
- Fixture initial poses/checkpoints are provisional test conditions.
- The 4 mm/px scale, sensor spacing, and optical footprint are assumptions.
- This is not an independent comparison of 20 mm and 24 mm vehicle performance.
- A physical sensor center/FOV measurement is still required before claiming hardware geometry.

Next, use the detailed CSV to identify sections where offset 0 is BOTH_WHITE or BOTH_DARK, inspect their local raster patches and trajectory overlays, and separate actual path deviation from sensor geometry artifacts. Only after that should the 20 mm and 24 mm full-course A/B comparison be repeated with a model whose geometry is independently parameterized.


## Nearest-black-pixel diagnosis (Run #88)

A second diagnostic measured the nearest exact-black raster pixel from the robot reference point and each sensor center (20 px search radius). This helps distinguish sensor-spacing effects from an already off-course simulated trajectory.

For the sections classified BOTH_WHITE at offset 0 with 3x3 sampling:

| Section | Spacing | Robot-center distance to black | Left sensor-center distance | Right sensor-center distance | Interpretation |
|---|---:|---:|---:|---:|---|
| R_outer_blue_junction_p75 | 20 mm | 13.34 px | 14.14 px | 10.77 px | The simulated robot is already well away from the black line. This is primarily a trajectory/recovery problem, not evidence that the sensor spacing is wrong. |
| R_outer_blue_junction_p75 | 24 mm | 13.34 px | 14.04 px | 10.77 px | Same off-course geometry. |
| L_large_curve_p75 | 24 mm | 0.00 px | 1.41 px | 1.41 px | Robot reference point is on black, but neither sensor center is centered on the stripe; sensor footprint/line width and local pose matter. |
| L_inner_blue_junction_p50 | 24 mm | 0.00 px | 1.41 px | 1.00 px | Same: robot reference point is on black, but both sensor centers are slightly displaced from it. |

This separates two failure mechanisms:

1. **Trajectory error:** R_outer_blue_junction_p75 is approximately 13 px from the black raster. Changing sensor spacing from 24 to 20 mm cannot repair a robot trajectory that has already departed from the line. Investigate the outer-junction recovery/turn path and fixture geometry separately.
2. **Sampling/line-width interaction:** L_large_curve_p75 and L_inner_blue_junction_p50 have their robot reference point on black, but both sensor centers are about 1–1.4 px from a black pixel. The current 3x3 raster footprint and normalized thresholds can therefore report BOTH_WHITE even when the robot reference point lies on the stripe. This needs a local patch/width analysis before selecting a footprint or changing thresholds.

Run #88 (commit `ffdd693f060f061a1252af06670873d17c4871ba`) completed successfully and its artifact was downloaded and inspected.
