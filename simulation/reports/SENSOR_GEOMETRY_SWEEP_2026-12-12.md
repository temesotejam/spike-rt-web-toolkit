# Sensor geometry sensitivity study (Run #72)

- Date: 2026-12-12
- Branch: `simulation`
- Workflow: Run #72
- Commit: `e336e6e8cfad52852c98dd37e64e9e66d7108ff7`
- Artifact: `16602278078`
- Scope: host raster model only; not a physical sensor measurement.

## Method

The CI sweep evaluated 15 combinations:

- Sensor center spacing: 16, 20, 24, 28, 32 mm
- Square sampling footprint: 1x1, 3x3, 5x5 pixels
- Raster scale: 4 mm/px (provisional)
- Lateral offset: -48 through +48 mm, in 1 mm increments
- Firmware calibration: left B black/white 26.4/82.4; right D 21.1/72.1
- Firmware line-state thresholds: dark <=45; white >=70

Each sensor sample follows the host RGB_I conversion and firmware reflection normalization path. The geometry and raster scale remain assumptions.

## Results

Intervals below are inclusive lateral offsets in millimeters. "Visible" means at least one normalized sensor value is below the firmware white threshold (70). "Edge" means one sensor is dark (<=45) while the other is white (>=70). "Both white" is the user's stated line-lost signature.

| Center spacing | Footprint | Visible intervals | Edge intervals | Both-white intervals | Both-dark count | Transition count |
|---:|---:|---|---|---|---:|---:|
| 16 | 1x1 | -22..13 | -22..-7, -2..13 | -48..-23, 14..48 | 4 | 0 |
| 16 | 3x3 | -26..17 | -22..-11, 2..13 | -48..-27, 18..48 | 4 | 16 |
| 16 | 5x5 | -26..17 | -22..-11, 2..13 | -48..-27, 18..48 | 4 | 16 |
| 20 | 1x1 | -24..15 | -24..15 | -48..-25, 16..48 | 0 | 0 |
| 20 | 3x3 | -28..19 | -24..-9, 0..15 | -48..-29, 20..48 | 0 | 16 |
| 20 | 5x5 | -28..19 | -24..-9, 0..15 | -48..-29, 20..48 | 0 | 16 |
| 24 | 1x1 | -26..-7, -2..17 | -26..-7, -2..17 | -48..-27, -6..-3, 18..48 | 0 | 0 |
| 24 | 3x3 | -30..21 | -26..-7, -2..17 | -48..-31, 22..48 | 0 | 12 |
| 24 | 5x5 | -30..21 | -26..-7, -2..17 | -48..-31, 22..48 | 0 | 12 |
| 28 | 1x1 | -28..-9, 0..19 | -28..-9, 0..19 | -48..-29, -8..-1, 20..48 | 0 | 0 |
| 28 | 3x3 | -32..23 | -28..-9, 0..19 | -48..-33, 24..48 | 0 | 16 |
| 28 | 5x5 | -32..23 | -28..-9, 0..19 | -48..-33, 24..48 | 0 | 16 |
| 32 | 1x1 | -30..-11, 2..21 | -30..-11, 2..21 | -48..-31, -10..1, 22..48 | 0 | 0 |
| 32 | 3x3 | -34..-7, -2..25 | -30..-11, 2..21 | -48..-35, -6..-3, 26..48 | 0 | 16 |
| 32 | 5x5 | -34..-7, -2..25 | -30..-11, 2..21 | -48..-35, -6..-3, 26..48 | 0 | 16 |

## Interpretation

1. The 24 mm spacing currently used by the host plant model creates a central BOTH_WHITE interval at offsets -6..-3 mm for all three tested footprints. This is a blind interval under the user's rule that BOTH_WHITE means the line has been lost. A similar central gap appears for 28 and 32 mm spacing.
2. The 20 mm spacing has a continuous visible interval and no BOTH_WHITE gap inside the tested tracking span for all three footprints. It also has no BOTH_DARK samples in this raster experiment.
3. The 16 mm spacing avoids a BOTH_WHITE gap but creates a four-millimeter BOTH_DARK interval. The user explicitly said BOTH_DARK must not be treated as line loss, so this is not automatically disqualifying, but it may require separate control behavior.
4. Increasing the footprint from 3x3 to 5x5 did not change the classification counts in this raster slice. This does not prove that the physical sensor's optical field of view is 3x3 or 5x5 pixels.
5. The D=L-R signal still cannot be used alone as a globally unique lateral-position estimate. State classification and S=L+R remain useful contextual signals.

## Recommended next simulation experiment

Use 20 mm center spacing as a candidate comparison, not as a claim about the real SPIKE sensor geometry. Keep the existing 24 mm model as the baseline. Run the same competition fixtures with both geometries and compare:

- checkpoint pass count
- LINE_LOST count
- timeouts
- cross-track error
- recovery entries and reacquisitions

Do not change the firmware PID gains based on this geometry-only study.

## Limitations

- 4 mm/px is not calibrated against physical course dimensions.
- Sensor centers and optical sampling footprint are not measured hardware values.
- The sample row is one straight-section raster slice, not the full course.
- Calibration values are the existing firmware defaults, not newly measured per-run values.
- Results are simulated only; no claim of real SPIKE sensor validation is made.


## Full competition-fixture A/B result (Run #77)

A host-only override was added so the existing 24 mm center-spacing baseline and a 20 mm candidate could run through the same firmware binary and all 12 competition fixtures. No firmware code or PID gain was changed.

- Run #77: success
- Commit: `0d1a20a14d1e979e56aa5d7a20f508d20d60ec8f`
- Artifact: `16602012794`

| Metric | 24 mm baseline | 20 mm candidate |
|---|---:|---:|
| Checkpoints passed | 8/12 | 8/12 |
| LINE_LOST | 2/12 | 2/12 |
| Scenarios executed | 12/12 | 12/12 |

The individual checkpoint outcomes were identical. Several trajectories changed slightly (for example, the right outer-corner trace shortened from 72 to 67 samples, while the left inner-blue-junction trace increased from 169 to 181 samples), but no fixture changed from pass to fail or fail to pass.

### Decision

Do not adopt 20 mm as the new host default based on this test. It improved the one-dimensional straight-slice classification continuity, but did not improve the 12-fixture competition score. Keep 24 mm as the baseline for now and retain the 20 mm override as an experimental comparison.

The next useful step is not another spacing guess. It is to examine the actual 2D course raster around the straight, curve, and junction fixtures, determine local line widths and sensor footprints in image coordinates, and then repeat the geometry sweep at those locations. Physical sensor center spacing/FOV still needs direct measurement or a known manufacturer specification before any hardware geometry can be claimed.
