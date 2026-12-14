# Ordered competition route exit and dynamic validation — 2026-12-14

## Scope

- Branch: `simulation`
- Main branch: unchanged
- Firmware/PID source: unchanged
- Route basis: user-confirmed R-course diagram
- Latest validation: GitHub Actions #252

## Route correction

The left course contained an erroneous waypoint `left_outer_curve_lower = [58, 490]`. This coordinate lies on the vertical branch leading toward marker 8, not on the branch where the track turns into the large-loop outer curve. The route therefore went upward on the straight branch and then reversed toward the curved branch.

That waypoint was removed. The route now leaves marker 3 at the actual junction near y=519 and follows the outer arc toward marker 4. The earlier small-loop exit correction is retained: the intermediate waypoint that caused a local reversal before marker 7 remains removed.

The route sequence remains:

`1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 8 -> 9`

Markers 5 and 6 are on the small loop. The small loop is completed before exiting toward marker 7; the large loop is not circumnavigated.

## Dynamic oracle changes

The dynamic truth-pose comparison uses:
- 10 ms integration step
- 110.773 ms motor response time constant
- 88 mm wheel diameter
- 144 mm track width
- 225 deg/s wheel-speed limit
- forward sensor offset 35 mm
- sensor spacing 24 mm
- provisional image scale 4 mm/px

Pure-pursuit lookahead was increased from 30 mm minimum / 0.5 s factor to 60 mm minimum / 0.8 s factor. At 60 mm/s, the tested lookahead is 60 mm.

The result now records:
- marker crossing times for markers 1–9
- ordered marker completion
- per-leg p95 and maximum cross-track error
- terminal marker crossing even when the simulation ends between telemetry samples

## Dynamic results at 60 mm/s

Selected sensor-friendly offsets:
- left route: -3 px (nominally -12 mm)
- right route: +3 px (nominally +12 mm)

| Route / condition | Ordered markers | Both-white fraction | One-dark/one-white fraction | p95 tracking error | Maximum tracking error | Duration |
|---|---|---:|---:|---:|---:|---:|
| Left / centerline | 1–9 | 5.10% | 24.83% | 3.99 mm | 29.38 mm | 194.91 s |
| Left / -3 px | 1–9 | 0.36% | 93.90% | 4.23 mm | 44.59 mm | 196.73 s |
| Right / centerline | 1–9 | 4.88% | 24.79% | 3.80 mm | 11.69 mm | 192.44 s |
| Right / +3 px | 1–9 | 0.05% | 94.68% | 3.82 mm | 12.22 mm | 193.61 s |

Both selected offset trials satisfy the current oracle quality limits (p95 < 20 mm and max < 50 mm) and pass all nine marker crossings.

The 6->7 exit-leg metrics are:

| Route / condition | 6->7 p95 error | 6->7 maximum error |
|---|---:|---:|
| Left / centerline | 4.60 mm | 10.01 mm |
| Left / -3 px | 4.58 mm | 10.55 mm |
| Right / centerline | 5.79 mm | 10.91 mm |
| Right / +3 px | 6.36 mm | 11.22 mm |

The selected offsets substantially improve the sensor-state distribution while leaving the 6->7 exit-leg tracking error close to the centerline baseline.

## Interpretation and limits

1. This is a kinematic truth-pose oracle, not the actual SPIKE-RT PID controller.
2. The controller has access to true pose; sensor readings are logged for evaluation and do not close the control loop.
3. The 4 mm/px scale and sensor mounting geometry are provisional.
4. The left -3 px trial has a larger maximum error (44.59 mm) than its p95 error; it passes the current 50 mm maximum threshold but should receive further robustness testing.
5. The offset values are candidates for subsequent sensor-feedback testing, not values to copy directly into firmware.
6. No real robot validation has been performed.

## Next step

Use the validated route and selected offset candidates as starting points for a sensor-feedback controller. Compare estimated lateral error from the two color sensors against truth pose, particularly through 3->4 and 6->7. Keep the centerline runs as baselines and do not change firmware PID gains until this sensor-based replay demonstrates reliable ordered traversal.
