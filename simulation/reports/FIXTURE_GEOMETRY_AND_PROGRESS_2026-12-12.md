# Fixture geometry and trajectory progress diagnosis — 2026-12-12

- Branch: `simulation`
- Latest workflow: Run #137
- Commit: `a348a6ecf203951ce86535f74518bdecfcc6da14`
- Artifact: `16605104634`
- Result: success; firmware host compile, sensor analysis, fixture validation, source-level tests and all 12 fixture runs completed.
- Main branch: unchanged.

## 1. A recovery experiment was rejected

A one-time opposite-direction curve scan after 900 ms was tested as a possible fix for the remaining L outer-junction loss.

It regressed the full-course result:
- R outer corner changed from pass to LINE_LOST.
- R inner blue junction changed from timeout to LINE_LOST.
- L outer blue junction still reached LINE_LOST.
- Aggregate checkpoint successes fell from 9/12 to 7/12.

The alternate scan and its test were reverted. The current baseline retains the earlier confidence-gated curve direction update and returns to 9/12. This is an intentionally rejected experiment, not an active feature.

## 2. Fixture start and checkpoint coordinates were checked

A new `validate_fixture_geometry.py` analysis checks each fixture against the reconstructed four-color raster. It models the actual host adapter's initial chassis offset, 35 mm forward sensor position, and 24 mm sensor spacing.

Findings:
- All 12 robot start reference points lie on black raster pixels.
- All 12 checkpoint coordinates lie on or very near black raster pixels (0–1.41 px nearest-black distance).
- In most fixtures, the D-side sensor begins directly on black and the B-side sensor is approximately 4–5 px from black, consistent with the host adapter's intended initial edge-following pose.
- The two inner-blue-junction starts are more ambiguous: both sensor centers are about 5–7 px from a black pixel because they are near the junction geometry.

This means the remaining failures are not explained by obviously white/off-course start points or checkpoints placed far from any black marking. However, a checkpoint lying on some black pixel does not prove it lies on the same branch/edge that the controller is expected to follow.

## 3. Closest checkpoint approach is now reported

`run_fixtures.py` now adds these metrics for every fixture:
- closest distance from the robot reference trajectory to checkpoint,
- closest trajectory point and time,
- final robot reference point,
- final distance to checkpoint,
- checkpoint radius.

The trajectory overlay now marks the closest-approach point and draws its gap to the checkpoint. This prevents a simple pass/fail boolean from hiding whether a run narrowly missed or followed a different branch.

### Remaining failing fixtures (24 mm / 3x3 baseline)

| Fixture | Closest distance to checkpoint | Checkpoint radius | Final distance | Failure type |
|---|---:|---:|---:|---|
| R_large_curve | 57.83 px | 12 px | 177.33 px | Timeout |
| R_inner_blue_junction | 72.96 px | 12 px | 248.81 px | Timeout |
| L_outer_blue_junction | 33.21 px | 12 px | 254.60 px | LINE_LOST |

The misses are not marginal threshold misses. The trajectories either follow a different part of the black marking or leave the intended branch.

## 4. Interpretation

### R_large_curve

The overlay shows the robot tracking the outer arc of the large circular marking while the checkpoint is on a different, inner-side arc. The nearest approach is still 57.83 px, far outside the 12 px radius. This is more consistent with a route/edge-selection or fixture-path-definition mismatch than a small PID tuning error.

### R_inner_blue_junction

The trajectory passes the junction but continues along a different connected marking than the checkpoint branch. This is a branch-selection problem candidate. More recovery strength is unlikely to solve it if the controller remains committed to the wrong connected edge.

### L_outer_blue_junction

The trajectory approaches within 33.21 px of the intended checkpoint but continues along the near-vertical black segment instead of following the blue-connected curved segment to the right. It subsequently reaches BOTH_WHITE and recovery limit. The key issue appears to be selecting/following the curved continuation through the blue junction, not simply increasing recovery time.

## 5. Next development priority

Do not change PID gains, sensor geometry, or recovery timing yet.

The next step is to add a junction-specific diagnostic that:
1. identifies the connected black/blue paths near each failing fixture;
2. overlays the selected path direction and actual trajectory;
3. measures whether the robot follows the straight continuation or the curved branch;
4. separates route selection from sensor-loss recovery.

Only after the intended branch and its robot-reference path are defined should we change firmware behavior. The current 9/12 baseline is retained.


## 6. 1x1 point-sampling full-course A/B (Run #139)

A 1x1 raster sample was tested against the 24 mm / 3x3 baseline. This is a host-model sensitivity test only; it does not represent the physical SPIKE color sensor's optical field of view.

| Configuration | Checkpoints | LINE_LOST |
|---|---:|---:|
| 24 mm / 3x3 px | 9/12 | 1 |
| 24 mm / 1x1 px | 8/12 | 1 |

The 1x1 model did not improve the outer-junction problem and reduced the checkpoint count by one. It also increased the miss distance on R_inner_blue_junction (77.52 px versus 72.96 px with 3x3). Keep 24 mm / 3x3 as the host baseline.

Run #139:
- Commit: `bb66ad6d2177dc23f1d79df98b865ce45adece05`
- Workflow: success
- Artifact: `16605654485`

## 7. Updated next step

The tested evidence does not support changing sensor spacing or raster footprint. A longer one-way curve recovery scan also regressed two previously passing fixtures and has been reverted.

The next useful change should target junction route selection. Specifically, determine why the controller follows the near-vertical black continuation at L_outer_blue_junction instead of the blue-connected curved continuation, and why the R_large_curve/R_inner_blue_junction trajectories follow a different connected edge than their checkpoints. Add branch/marking-aware diagnostics first; do not change PID gains or sensor geometry yet.
