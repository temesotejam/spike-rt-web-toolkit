# Curve recovery direction investigation — 2026-12-12

## Scope

- Repository: `temesotejam/spike-rt-web-toolkit`
- Branch: `simulation`
- Main branch: untouched
- Baseline comparison: Run #115, commit `6af092e954eb630e0c1f9198dcf04eb57a3dc6c1`
- Diagnostic run with recovery telemetry: Run #118, commit `ac6b175f53688d56e39ba0d0d07b9343a0e72feb`
- Controlled steering-polarity experiment: Run #120, commit `edf257bc2db676bc48ac623508a59fad1fcfebac`
- Curve recovery change + regression test: Run #122, commit `28e6cb948fcecab3034e584e88d736c842b12a53`
- Latest successful artifact: `16605616192`

All results are host simulation. They are not physical SPIKE hardware validation.

## Findings from Run #115/#118 logs

The failed right outer blue-junction fixture showed:

1. The initial boundary evidence was asymmetric, then the sensors crossed into the opposite edge.
2. Recovery began in curve mode with a direction inferred from the yaw rate at the instant of loss.
3. The curve-recovery branch kept following that initial direction and did not consume later confirmed opposite-edge evidence.
4. In the baseline trace, the robot continued turning away from the line and ended in BOTH_WHITE until the recovery time limit.

The old curve branch bypassed the normal recovery escalation logic. That meant the recovery direction could become stale after the line crossed to the other sensor.

## Controlled steering-polarity A/B

A compile-time `LINE_STEERING_POLARITY` parameter was added with default `+1.0f`. A host-only full-course comparison compiled a second firmware binary with `-1.0f`, changing only the sign of the normal PID edge error.

| Variant | Checkpoints | LINE_LOST |
|---|---:|---:|
| Default polarity (+1), 24 mm / 3x3 | 9/12 | 1 |
| Reversed polarity (-1), 24 mm / 3x3 | 4/12 | 8 |

The reversed polarity performed substantially worse. Keep the production default at +1. The compile-time override remains useful as a diagnostic but must not be enabled in the normal firmware build.

## Implemented curve-recovery correction

In curve recovery only, when:
- the sensor state is the opposite boundary, and
- the side estimator confidence reaches `LINE_SIDE_SCAN_CONFIDENCE`, and
- the confirmed `line_side` is non-zero,

the recovery arc direction is updated to the newly confirmed side.

This prevents the recovery arc from blindly following a stale direction captured at initial loss. A short diagnostic log records when the arc direction is reversed.

A source-level regression test verifies that the curve branch uses the opposite-edge and confidence gate before changing direction.

## Full-course result

Run #115 baseline versus Run #122 corrected recovery:

| Fixture | Run #115 | Run #122 |
|---|---|---|
| R_straight | Pass | Pass |
| R_outer_corner | Pass | Pass |
| R_large_curve | Timeout | Timeout |
| R_small_curve | Pass | Pass |
| R_outer_blue_junction | LINE_LOST | Pass |
| R_inner_blue_junction | Timeout | Timeout |
| L_straight | Pass | Pass |
| L_outer_corner | Pass | Pass |
| L_large_curve | Pass | Pass |
| L_small_curve | Pass | Pass |
| L_outer_blue_junction | LINE_LOST | LINE_LOST |
| L_inner_blue_junction | Pass | Pass |

Aggregate:
- Run #115: 8/12 checkpoints, 2 LINE_LOST
- Run #122: 9/12 checkpoints, 1 LINE_LOST

Run #122 logs for `R_outer_blue_junction` explicitly show:
- recovery initially entered with `curve=1 dir=1`
- opposite-edge confidence later reached 100
- `BOUNDARY curve scan reversed dir=-1 conf=100`
- `BOUNDARY reacquired`

This is direct evidence that the new direction update was exercised and the fixture recovered.

## Remaining issues

1. `L_outer_blue_junction` still reaches the recovery limit. Its log shows a later curve recovery beginning with `side=1 conf=40 dir=1`, followed by BOTH_WHITE readings and no opposite-edge evidence. Do not assume the same fix applies; inspect its local trajectory and sensor states separately.
2. `R_large_curve` and `R_inner_blue_junction` remain checkpoint timeouts without a terminal LINE_LOST. These need trajectory/checkpoint and progress analysis, not recovery-direction tuning alone.
3. The fixture start/checkpoint poses are provisional. Confirm that the L/R mirrored fixture goals lie on the intended track before treating a timeout as a firmware-only defect.

## Next step

Keep 24 mm / 3x3 and default steering polarity. Investigate `L_outer_blue_junction` by overlaying its trajectory against the local black/blue marking and checking whether it misses the curve before recovery begins. Then separately analyze why the two right-side timeout fixtures continue moving without reaching their checkpoints.

Do not change PID gains, thresholds, or physical geometry based on these host-only results.
