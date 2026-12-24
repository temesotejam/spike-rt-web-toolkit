# V8: wheel-primary straight cruising, landmark anchoring and section gain scheduling (2026-12-24)

**Simulation only; no changes to actual hardware program or web flasher.**

## Requirements and geometry

Tire diameter **88 mm**, track **144 mm**, unchanged from assignment robot (user confirmed). Do NOT treat a provisional image-scale fit as wheel/track calibration. Physical front sensor center 80 mm (10 LEGO hole pitches), sensor spacing 24 mm; other mounting/footprint still provisional.

Wheel odometry primary when travelling with relatively constant speed. Gyro retained for short turns, discrepancy and backup; stationary gyro calibration retained in post-grid control. No frequent acceleration/deceleration and no tight margins at edge switches. Fast steady cruise mainly on long observable straights; slow corners, branches, crossings and red approach. Loss, early-red, unresolved-lap guards override cruise. Use verified color and geometry to correct relative heading/local distance origin. Do not infer full pose from one color sample. Red braking immediate (already cup contact).

Gain schedules by physical section, not instantaneous reflectance, derivative or base speed. First/middle/final straights, large arc, difficult corner/edge switch, small loop. Section identity from existing corner/sequence state, conservative encoder window and qualified color; 80/250 ms dwell and continuous 240 ms transition; antiwindup and output slew limits kept. Integral gain changes preserve previous I contribution.

## Field log analysis (raw private logs not included)

Completed L: 1297 rows, 129.6 s CSV; latest incomplete L: 394 valid rows to 39.3 s, physical run 114.04 s. R export available only first 8 rows previously. No independent true pose. Initial 3–20 s yaw slopes (deg/s): old encoder +.012, gyro -.323, gap -.335; newer +.175/+.114, gap -.060. Old ~42.6 deg residual likely includes gyro bias, not proof. Fixed gyro correction would not generalize.

compare_course_v8.py: identical signed wheel distance and 80 mm sensor offset against ordered raster route. Nominal distances both poor; shared distance ratio .777798 (10.3767 m image route / 13.3411 m wheel travel) diagnostic fit using completed run. Shared ratio old wheel 57.48 mm average centerline distance vs gyro 93.52 mm; partial 24.49 vs 28.07 mm. Final straight yaw medians -171.4 / -209.7 deg versus map -180 deg. No change of actual diameter/track.

replay_landmarks_v8.py: manually associated four sustained blue detections to four map blue intervals, manually recognized straight windows, update only at end of qualified window. Shared scale old raw wheel 57.5 mm / anchored 36.3; gyro 93.5 / 69.1; 70/30 fused 24.5 / 21.6. Apparent error cancellation not proof of transferable weighting. Latest partial log no material improvement. Red event in text not sampled in CSV; no red endpoint reset in comparison. See JSON summaries.

## Candidates

- yaw_v8: initial 6 s optical-gated differential drift regression; underperformed.
- landmark_v8: compare wheel-primary (70/30), previous 50/50, speed smoothing, adaptive 70/30 in observed straight zones / 50/50 difficult sections. feature_anchor_v8.h uses controller-visible evidence only. Expected relative heading from observed first, middle and final straight. Accept 0.85 s sustained visible straight; first as reference, later compare relative heading change 90/180 deg; bounded correction applied to future encoder/gyro increments only. No retroactive turn-counter change. Implausible error rejected; raw CSV preserved. First three blue anchors register local confirmed-event distance (NOT exact map coordinate or color onset). Final blue requires sustained blue then black and previously confirmed three marks; used as local final cruise/heading reference. Existing route switches and local distance references authoritative; no absolute X/Y snap.
- Cruise stable evidence 0.40s, near fixed mean stage target (up to 245 dps, alternate 210 dps), up ramp 135 dps/s and down 200 dps/s in confirmed corridor, planned slowdown before window end. Loss/crossing/recovery/red/severe rate/blue/uncertainty take priority. Preserve wheel ratio. Full width feedback on eligible straight, edge control at critical areas.
- gain-a minimal, gain-b softer, gain-c balanced. Provisional gain-c table:

| Section | KP | KI | KD |
|---|---:|---:|---:|
| Straight | 1.000 | .075 | .080 |
| Large arc | 1.500 | .080 | .100 |
| Corner / junction / edge switch | 1.600 | .080 | .100 |
| Small circle | 1.500 | .070 | .090 |

Existing special line-feedback/FF terms stay active; schedule applies to base PID. gain-c-fused passes same wheel-primary relative heading to front tangent estimator and red handoff; post controller retains stationary IMU recalibration and physical grid-line correction. gain-c-handoff instead corrects gyro offset/bias at handoff.

## Comparisons (80 mm / 14 mm footprint)
- Initial v8 straight calibration: 5 profiles x 2 routes x 3 disturbances; v7 front 30/30 and integrated 20/30; yaw-cal-center 28/30,17/30; yaw-cal-center-local-handoff 29/30,16/30. Rejected.
- Exploratory wheel/cruise sweep, 16 each: low/high gyro drift, wheel residual, weak blue 85%, nominal/real_d L/R. Wheel30 front 15/16 vs baseline 16/16. Landmark + cruise recovered 16/16, not higher integrated success. Historical exploratory screen contains early L bookkeeping variant; gain screen is final implemented L/R version. Candidate named cruise-gyro is original 50/50 with cruise, NOT gyro-only.
- Gain suite same 16: gain-a 16/16 front and 11/16 full; gain-b 16/16 / 9/16; gain-b-slow 16/16 / 10/16; gain-c 16/16 / 12/16; original v7 16/16 / 13/16. Gain-c first/mid/final straight qualification 16/14/12 of 16, final blue confirmed 13/16. Missing feature: no fabricated position correction. Gain-c 9–13 gain switches, mean 10.75 per ~108 s front.
- Same 16 paired tests, approximate straight windows from encoder distance; 100 ms log, per-run means averaged:

| Window (encoder mm) | Baseline speed mm/s | gain-c speed mm/s | Baseline mean abs command change dps | gain-c mean abs command change dps |
|---|---:|---:|---:|---:|
| first 350–1100 | 105.47 | 140.21 | 27.91 | 10.04 |
| middle 2820–3200 | 101.59 | 110.59 | 32.18 | 13.44 |
| final 9410–9740 | 108.38 | 116.06 | 35.09 | 10.46 |

Command change = mean absolute difference between consecutive 100 ms common-mode wheel command values, not physical acceleration. Measured travel speed change also declines (8.21→6.57, 9.55→7.71, 9.37→6.75 mm/s per 100 ms). Whole front time remains ~107 s; no achieved overall speedup claim.
- Held-out (high drift inverse, wheel discrepancy inverse, branch-slip holdout, 95% directional blue dilution; L/R x real_a/real_d): baseline/gain-c each 12/16 front, integrated 8/16 vs 6/16. 4 severe 95% fail front; no blind forced switch. 95% dilution is a strong hypothetical stress, not a measured frequency. Gyro-bias-only handoff also 12/16 front and 6/16 full.
- Fused handoff screen: 16/16 front and 13/16 full, restoring baseline paired full rate.
- Feature unit tests pass: interrupted straight, no skipped/duplicate color anchors, false brief final blue rejected, wrapped heading, bounded correction, no jumps, gyro gap.
- Full success includes physical envelope, cup clearance, correct route/marker order, grid 4+3 crossings and 240 s cap. Post-grid timeouts/pose variability remain. No real-machine guarantee, no main drive change.

## Reproduction

From this directory:

    cc -std=c11 -Wall -Wextra -Werror test_feature_anchor_v8.c -lm -o /tmp/test_feature_anchor_v8 && /tmp/test_feature_anchor_v8
    python run_field_suite.py --output /tmp/v8_gain --profiles lap-gyro-low lap-gyro-high lap-wheel-residual lap-dir85 --candidates lap-final-center:baseline landmark-adapt-cruise:baseline gain-a:baseline gain-b:baseline gain-c:baseline gain-b-slow:baseline gain-b-handoff:baseline gain-c-fused:baseline --disturbances nominal real_d
    python run_field_suite.py --output /tmp/v8_holdout --profiles lap-gyro-high-inverse lap-wheel-residual-inverse field-branch-holdout lap-dir95 --candidates lap-final-center:baseline gain-c:baseline gain-c-handoff:baseline gain-c-fused:baseline --disturbances real_a real_d

Final held-out fused handoff: 12/16 front, 7/16 including grid; aggregate across screen and holdout 28/32 front and 20/32 full. Baseline 28/32 and 21/32 respectively. Consult paired CSV outcomes; candidate remains experimental.
