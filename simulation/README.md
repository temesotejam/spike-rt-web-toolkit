# Line tracer simulation

## Validation protocol
- Preserve main until validation passes.
- Separate recorded sensor replay from closed-loop simulation.
- Use 88 mm wheel diameter and 144 mm track as provisional geometry.
- Compare 100, 150, 200, 250 and 300 mm/s targets.
- Evaluate lateral error, recovery direction, recovery success, completion and time.
- Do not treat simulated completion as hardware validation.
- Calibrate motor dynamics and sensor response from actual logs before claiming predictive accuracy.

## Firmware parity (2026-12-11)
The existing Python Controller is an experimental comparison controller, not a port of PID_Line_Tracer_V2.c. Its visibility threshold (85), offset/yaw steering, four-second search and 350 ms rejoin differ from the firmware's state classification, PID, three-second/120 mm recovery bounds and 600 ms rejoin. Existing completion rates must not be attributed to the firmware.

Next validation target: execute the firmware control logic in a host harness with simulated sensor, encoder and motor interfaces; compare against the experimental Python controller under identical conditions. Preserve the existing 10 Hz logging contract and keep hardware validation separate. Goal Hunter integration is deferred until line tracing is practical.

## R-course color-anchor and robustness experiment (2026-12-17)
- Keep the successful timer-only R-course configuration (`90°, T2=4 s, T6=3 s, T7=3 s, final=80°, 25 dps partial bias, 350 ms`) as the nominal regression gate. All route experiments remain opt-in; main is unchanged.
- The optional `ROUTE_T2_COLOR_ANCHOR=1` waits for qualified blue then black at the large-loop entry; T2 becomes a post-clear delay. The default retains the event-1 timer. This experimental anchor does not use map coordinates.
- `compile_check.py` produces `r_course_robustness.json` and per-case traces. Each pinned candidate is tested unchanged on nominal, start lateral ±4 mm, start heading ±3°, 22/26 mm center spacing, and 1/5 px footprint, one variable at a time. These are provisional stress conditions, not measured tolerances.
- A strict pass requires checkpoint and markers 1–9 in order, exactly events 1–8, one small-loop lap, no crossing failure or line-lost stop, normal host exit, and max sampled chassis distance from the actual black/blue markings ≤6 px (24 mm). A marker pass after multiple loops is rejected. A nominal baseline regression fails CI; remaining stress failures are reported rather than hidden. Do not interpret CI success as robust completion or hardware readiness.
- Local replay reproduced the previous nominal 123.103 s host-clock trace. Color anchoring found a 121.002 s nominal trace and additional individual perturbation successes, but no candidate passed all nine cases. Start/spacing failures around events 1 and 2 and later loop exits remain open; do not promote to main.
- A further opt-in `ROUTE_CROSS_GAP_US=100000` variant tolerates a 100 ms observation gap during edge crossing, releasing the crossing bias and retaining the original total time and distance bounds. Local replay of the same color-footprint candidate increased strict passes from 2 to 3 of 9 (nominal, −4 mm start, 5 px footprint). Gap handling defaults to zero tolerance, and the original edge-crossing behavior is covered by existing tests.

## R-course branch steering and opposite-edge rejoin (2026-12-17)
- Experimental branch assist adds a bounded left steering bias (-20 dps) only after qualified blue while waiting for event 2, only during normal line tracking, for at most 350 ms or 80 mm. It cannot retrigger in the same route stage. This is local color feedback, not map navigation.
- Cap base wheel speed at 85 dps only during an active edge crossing. Optional recovery exit accepts three stable observations of the full opposite edge, returns to the existing signed normal controller, and preserves the target edge. Neither feature changes the default build.
- Pinned primary candidate `branch_rejoin`: same 185/100/95/225 dps speed limits, 25 dps / 350 ms partial crossing, 35 dps full crossing bias, 100 ms gap, 90° first-corner trigger, T2=0.3 s after qualified blue-to-black, T6=3 s, T7=2 s, 65° final-corner trigger, minimum small-loop yaw 300° and distance 500 mm. The alternative `branch_yaw_anchor` instead permits lap arming during blue, with a 280° / 1400 mm gate and opposite-edge rejoin disabled. All parameters are opt-in.
- Local closed-loop host evaluation: previous color/gap candidate 3/9 strict passes, primary 7/9, alternative 6/9. Primary nominal time 123.903 s vs previous 121.002 s; nominal maximum chassis distance 4.0 px (16 mm), small-loop revolutions 1.207. Primary failures: +3° initial heading and 1 px sensor footprint.
- A separate 14-case holdout (not used for selecting the candidates) covers ±2/±6 mm, ±1.5/±5°, 23/25 mm center spacing, and all four ±4 mm/±3° combinations. Previous 2/14, primary 8/14, alternative 6/14 strict passes locally. Thus the primary passes 15/23 total, but sensitivity is not monotonic and still needs work. It is not ready for hardware promotion. The 9-case primary regression is checked in CI, and the holdout is published separately as `r_course_holdout.json`.

## R-course calibrated IMU/encoder heading fusion (2026-12-17)
- Optional `ROUTE_IMU_HEADING=1` fuses **relative yaw increments** for route corner and lap events. `ROUTE_IMU_WEIGHT=0.5f` weights the fresh calibrated gyro and encoder equally. Default remains encoder-only; ordinary line PID and distance odometry are unchanged. Before using the IMU, stand still for gyro bias calibration (400 samples / nominally 1 s at 400 Hz). If the IMU is uncalibrated, repeated, stale (>20 ms), has a sampling discontinuity, or produces an implausible angle/rate, the estimator uses encoder increments and rebases the next valid gyro sample without snapping to a different absolute heading.
- `simulation/host/check_route_imu.py` compiles the actual firmware and executes four pinned builds: each previous candidate (`branch_rejoin`, `branch_yaw_anchor`) with encoder-only and 50% fusion. Use `python simulation/host/check_route_imu.py` after raster reconstruction. The separate CI job `imu-validation` runs the heading unit tests and 168 unique closed-loop trials (42 conditions per build; nominal is shared across matrices). It publishes `r_course_imu_validation.json` and per-condition traces. All paired tests use a 1.5 s initial stationary delay, except the uncalibrated case (200 ms); host timestamps therefore include this delay. The existing original line-simulation workflow remains unchanged in its original job.
- Host-only provisional plant stress includes motor time constant ±20%, one wheel's effective ground radius ±2% (encoder still reports motor angle), sensor forward offset 33/37 mm (nominal 35 mm), RGB gain ±5% (10 stress plus nominal). The independent gyro matrix includes pre-start bias ±1.5 dps, post-start residual drift ±0.1 dps, 0.3–1 s simulated sample dropouts at different route segments, dropout combined with one wheel radius mismatch, and uncalibrated fallback. These are selected stress cases, not measured IMU accuracy or hardware failure rates.
- Local strict-pass results (same gates as previous R-course experiments):

  | Candidate | Original geometry | Extra geometry | Plant (incl. nominal) | Gyro |
  |---|---:|---:|---:|---:|
  | branch_rejoin / encoder | 7/9 | 8/14 | 2/11 | 8/9 |
  | branch_rejoin / 50% fusion | 7/9 | 8/14 | 3/11 | 8/9 |
  | branch_yaw_anchor / encoder | 6/9 | 6/14 | 6/11 | 8/9 |
  | branch_yaw_anchor / 50% fusion | 6/9 | 6/14 | 8/11 | 9/9 |

  Both fused candidates trigger event 1 in all four wheel-radius cases, versus none with encoder-only. The yaw-anchor variant completes two of those four entire routes and passes the dropout/reacquisition checks. The primary branch-rejoin variant remains stronger on the original geometry matrix; no single candidate wins all matrices. Do not select a candidate based on known test perturbation at runtime, or promote to main/hardware. Remaining failures include slower motor response, some wheel-radius signs, and 1 px footprint.

## R-course adaptive branch and bounded loop-exit qualification (2026-12-17)

The two new **opt-in** candidates preserve the previous encoder and fused
configurations. Both keep the line PID and crossing/loss limits. No course
coordinates enter the firmware.

- `ROUTE_T2_ADAPTIVE_HEADING=1` references yaw at event 1, adds a bounded
  leftward assist toward a 10° relative turn (5 dps/deg, maximum 40 dps),
  and gates event 2 during the qualified first-blue window (2.2 s / 100 mm
  maximum). The existing blue-to-black and T2 qualifications still apply.
  Assistance is disabled while recovery is active or the line is invisible;
  window exhaustion returns to the original color/timer rule.
- `ROUTE_LAP_EXIT_QUALIFY=1` separates arming an exit-blue observation from
  switching the edge. The new pinned candidate arms at 250° accumulated
  loop yaw and 1000 mm traveled (including while blue is visible), then
  requires 295° yaw, at least 100 ms since the latest blue observation,
  and the existing three consecutive black observations. Blue fragments
  refresh the observation. An observation expires after 1 s or 80 mm,
  without toggling edges. The threshold is relative odometry, not a map
  position. Both new options default to disabled.
- `branch_adaptive_heading` is the original heading-assist experiment with
  T7=2.5 s, lap300/500, no arm-on-blue. `branch_adaptive_exit` adds the new
  loop gate. Both use calibrated 50% IMU fusion.
- The negative residual gyro drift case previously missed the first exit
  mark because it armed the lap gate after blue disappeared. The new
  candidate completes this condition in one lap. The two independent C
  unit tests check bounded windows, reset, wrap, invalid input, visibility,
  recovery, blue expiry and black confirmation.
- `check_route_imu.py` now tests six pinned builds under 74 distinct
  scenarios each (444 closed-loop runs). In addition to the four original
  matrices, `route_compound_cases.json` pins 16 previously observed
  combined perturbations (seed 20261217) and 16 separate held-out combined
  perturbations (seed 20261218, generated before running the pinned builds).
  Each combines initial offset, heading, spacing, forward sensor position,
  motor response, individual wheel radii, RGB gain and residual yaw drift.
  These are provisional simulation stresses, not measured tolerances.
  The new holdout is reported without tuning a pass-count threshold.

Local strict-pass results (nominal is shared by geometry and plant):

| Candidate | Geometry | Extra geometry | Plant | Gyro | Combined recheck | New combined holdout | Unique total |
|---|---:|---:|---:|---:|---:|---:|---:|
| branch_rejoin / encoder | 7/9 | 8/14 | 2/11 | 8/9 | 7/16 | 10/16 | 41/74 |
| branch_rejoin / 50% fusion | 7/9 | 8/14 | 3/11 | 8/9 | 9/16 | 9/16 | 43/74 |
| branch_yaw_anchor / encoder | 6/9 | 6/14 | 6/11 | 8/9 | 7/16 | 9/16 | 41/74 |
| branch_yaw_anchor / 50% fusion | 6/9 | 6/14 | 8/11 | 9/9 | 8/16 | 6/16 | 42/74 |
| branch_adaptive_heading | 8/9 | 10/14 | 10/11 | 8/9 | 8/16 | 12/16 | 55/74 |
| branch_adaptive_exit | 7/9 | 14/14 | 11/11 | 9/9 | 12/16 | 13/16 | **65/74** |

The final candidate's nominal host timestamp is 122.103 s (same 1.5 s
stationary pre-start delay as the preceding IMU matrix); it is 2.8 s faster
than the heading-only candidate. The original 22 mm spacing condition
regresses: all eight route switches occur, but final-straight line recovery
times out. The 1 px footprint still fails the first crossing. Seven combined
scenarios remain unsuccessful. No candidate may be selected at runtime
based on a known test perturbation; do not promote to main or presume
physical robot readiness.

## R-course final-straight rejoin, relative distance switches and corner reference (2026-12-17)

Two additional optional candidates, with the existing line PID, loss limits,
and all earlier A/B candidates retained:

- `branch_partial_rejoin`: `ROUTE_PARTIAL_FINAL_REJOIN=1`. Only after event 8
  (no more edge changes), and at least 1 s into ordinary recovery, a
  consistently asymmetric partial transition can return to normal PID:
  3 stable same-side observations, fresh side confidence, contrast >=40,
  lower normalized reflection <=65. It uses the existing rejoin speed ramp;
  white/white, dark/dark, low confidence or incomplete observation cannot
  qualify. The existing recovery bounds are not changed.
- `branch_distance_exit` adds `ROUTE_DISTANCE_SWITCH=1`, signed relative
  encoder travel 220 mm from event 5 to 6 and 240 mm from event 6 to 7,
  instead of the fixed 3/2.5 s delays. The distance reset is anchored
  at the actual event; reverse travel cannot advance the gate. Continue
  to require a visible line and completed crossing/settling. An 8 s
  deadline or invalid odometry terminates the run rather than switching
  blindly. `ROUTE_LAP_EXIT_LEFT_GATE=1` additionally requires B's
  normalized reflection <=85 at the qualified loop exit, avoiding the
  premature blue-to-black switch while B still reads full white.
  `ROUTE_CORNER_FIRST_REF_MIN_DEG=80.0f` bounds the stored reference
  increment at the first qualified initial corner: a brief rate pause
  around 77° otherwise leaves the second corner beyond the 105° detection
  window. This does not modify the measured yaw or actual steering.
  All options remain disabled in the default firmware.

The 74 previously used scenarios are a **regression set** now; the independently
generated 24 new combined cases (seed 20261219, pinned in
`route_followup_holdout.json` before running the final fixed candidates) are
reported without a success-count gate. The three comparable builds run these
24 cases; all eight builds run the original 74 (664 closed-loop runs total,
in addition to C unit tests). The strict criteria remain checkpoint order,
one small loop, all eight ordered switches, no failed crossing or distance
switch, clean host exit, and maximum chassis-center line distance <=6 px
(24 mm in this course raster).

| Candidate | Geometry | Extra geometry | Plant | Gyro | Combined recheck | Earlier combined holdout | Prior 74 | Fresh 24 | Total 98 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| branch_adaptive_exit | 7/9 | 14/14 | 11/11 | 9/9 | 12/16 | 13/16 | 65/74 | 21/24 | 86/98 |
| branch_partial_rejoin | 8/9 | 14/14 | 11/11 | 9/9 | 12/16 | 13/16 | 66/74 | 21/24 | 87/98 |
| branch_distance_exit | 8/9 | 14/14 | 11/11 | 9/9 | 14/16 | 15/16 | **70/74** | 20/24 | **90/98** |

Nominal host duration is 119.903 s for `branch_distance_exit` vs 122.103 s
for both preceding candidates (same host time/initial delay). All prior
strict passes are retained. New passes are spacing22 (partial rejoin),
combined_00, combined_04, unseen_01 and unseen_12. The remaining original
failures are footprint1, combined_01, combined_11 and unseen_07.
The fresh set is **not uniformly improved**: fresh_11 now passes, fresh_16
and fresh_18 regress, and fresh_15/21 still fail. The new gate parameters
have not been tuned against these fresh outcomes. This is provisional
simulated robustness, not a measured hardware success probability.
Do not select a candidate based on known scenario or promote to main.

## R-course scoped crossing reacquisition and minimum entry pulse (2026-12-17)

The opt-in `branch_reacquire` candidate retains `branch_distance_exit` and adds:

- `ROUTE_CROSS_SECOND_GAP_US=300000U` after event 2 and
  `ROUTE_CROSS_FINAL_GAP_US=200000U` after event 8 (ordinary first and other
  crossings remain at 100 ms in this candidate). The gap is only a finite
  wait for a fresh visible observation: crossing bias is zero while the
  line is invisible/recovery active, the ordinary recovery controller
  remains active, the three-sample edge confirmation is unchanged, and
  the original 1.5 s / 100 mm crossing bounds are never restarted.
- `ROUTE_PARTIAL_MIN_HOLD_US=60000U`: if event 4 arrives less than 60 ms
  after event 3, retain an **already active** event-3 pulse in its original
  direction. Do not restart its timer or revive a stopped pulse. The existing
  maximum 350 ms, visibility, recovery and both-dark gates still terminate
  steering. This addresses the very short blue-to-black transition.
- Default macros retain the old behavior; the ordinary crossing API is
  preserved. New unit tests cover state-dependent gaps, timer wrap,
  confirmation reset, original crossing limits and non-restarting pulse.
  The validation summary now includes the earlier 24-case recheck and the
  new 24-case holdout explicitly.

Parameters were pinned using the previous 98 scenarios. The new separate
24-case set (seed 20261220, `route_reacquire_holdout.json`) was generated before
evaluating this fixed configuration, and is reported without a pass-count
gate. Nine builds run the original 74 cases, four run the 24 earlier combined
recheck cases, and three run the new 24 scenarios: 834 closed-loop runs plus
seven C unit tests.

| Candidate | Original 74 | Earlier 24 | Known 98 | New 24 | Total 122 |
|---|---:|---:|---:|---:|---:|
| branch_adaptive_exit | 65/74 | 21/24 | 86/98 | 18/24 | 104/122 |
| branch_distance_exit | 70/74 | 20/24 | 90/98 | 18/24 | 108/122 |
| branch_reacquire | 72/74 | 22/24 | 94/98 | 20/24 | **114/122** |

Compared to the distance-exit candidate, all 108 previously passing
conditions are retained, including all 18 previously passing new scenarios.
New passes: combined_01, combined_11, fresh_16, fresh_18, new_16, new_20.
Nominal duration stays 119.903 s. Remaining known failures: footprint1,
fresh_15, unseen_07 and fresh_21. New-set failures: new_02, new_05, new_13,
new_21. This establishes observed simulator robustness, not a measured
hardware success probability. No map coordinates enter the firmware.
Do not promote to main or assume physical robot readiness.

## R-course late branch cue and pre-final-corner recovery (2026-12-17)

The experimental `branch_late_rejoin` candidate retains `branch_reacquire`
with two default-off switches:

- `ROUTE_LATE_BRANCH_ASSIST=1`: when the ordinary event-2 assistance window
  has ended, the qualified blue-to-black transition and both low-reflection
  sensors (B <=45, D <=30) can arm one additional local correction. Its yaw
  reference is captured at the original qualified blue observation; the
  correction targets 18 degrees relative to that reference, capped at
  40 dps of differential command for at most 600 ms or 40 mm. No restart,
  no motor bias without a visible line, no bias while recovering, and the
  original PID and black-confirmation requirements remain in force. The
  event-2 heading gate opens on success or timeout, not on an assumed route
  position. No external map coordinates or scenario-specific settings.
- `ROUTE_PRE_FINAL_REJOIN=1`: the existing asymmetric partial-reflection
  recovery gate can also run while waiting for the final 90-degree corner,
  but only after event 7's edge is acquired and the settling interval ends.
  The full one-second recovery delay, confidence, repeated observation,
  contrast, and recovery time/distance limits are unchanged. The final
  corner and red-stop event sequence is not bypassed.

The original 122 cases are now a regression set. In the next 24-case set
(seed 20261221, `route_late_rejoin_holdout.json`, generated before running the
fixed combined candidate), no fresh success-count threshold is imposed.
The ten candidates run the original 74, five the first 24, four the second
24, and two the third 24: 1,004 closed-loop simulations plus seven C unit
suites (including new one-shot, expiry, visibility, recovery, sensor, yaw,
and pre-final phase-gate tests).

| Candidate | Original 74 | First 24 | Second 24 | Known 122 | Independent 24 | Total 146 |
|---|---:|---:|---:|---:|---:|---:|
| branch_reacquire | 72/74 | 22/24 | 20/24 | 114/122 | 21/24 | 135/146 |
| branch_late_rejoin | 73/74 | 23/24 | 22/24 | 118/122 | 21/24 | **139/146** |

All 135 prior strict passes are retained; new passes are unseen_07,
fresh_21, new_13 and new_21. Nominal duration stays 119.903 s. Maximum
chassis-center line distance among passing trials is 5 px (20 mm). The
seven remaining failures are footprint1, fresh_15, new_02, new_05 and
late_holdout_14/15/19. The independent set is unchanged, not improved;
these are provisional stress tests rather than measured hardware tolerances.
The default firmware, main branch and Pages deployment are not promoted.

## R-course persistent dark-overlap entry cue (2026-12-17)

`branch_overlap_entry` retains `branch_late_rejoin` and enables only
`ROUTE_OVERLAP_ENTRY_ASSIST=1` (default off). At the first small-loop
entry, during the qualified event-4 to event-5 phase, neither sensor can
resolve the edge while both see the overlapping black markings. Require
16 consecutive strongly dark normalized samples (B/D <=12; nominally 160 ms
at a 10 ms control period), visible line, no recovery, local travel <=360 mm
since event 4, accumulated lap yaw >=-45 degrees and yaw rate >-20 dps.
Then apply a **one-shot** rightward 45 dps differential assist, with base
speed capped at 65 dps, while the ordinary PID remains active. Stop on
opposite-edge observation (B>=70/D<=45), phase change, invisibility,
recovery, non-finite input, 650 ms, or 45 mm of travel, whichever occurs
first. Never re-arm within the run. It does not alter any event predicate,
line-loss bound, current edge target, or map coordinate. Unit tests cover
persistence, guards, expiry, wrap, reset, and non-rearming behavior.

The 146 earlier conditions and the 24 cases from seed 20261222 (used to
assess a rejected late-crossing bias) are now the 170-case regression set.
The selected overlap configuration was fixed before testing the new
seed 20261223 (24 cases, `route_overlap_entry_holdout.json`); report this
independent result separately with no success-count gate.
There are 1,246 closed-loop simulations (11 candidates on 74 original
cases, 6 on the first 24, 5 on the second 24, 3 on the third 24, and 2
on each of the fourth and fifth sets of 24), plus eight C unit suites.

| Candidate | Previous 146 | Fourth 24 (recheck) | Known 170 | Independent 24 | Total 194 |
|---|---:|---:|---:|---:|---:|
| branch_late_rejoin | 139/146 | 22/24 | 161/170 | 23/24 | 184/194 |
| branch_overlap_entry | 143/146 | 22/24 | 165/170 | 23/24 | **188/194** |

New passes: new_02, late_holdout_14/15/19, entry_holdout_05. One newly
observed regression is entry_holdout_06: the initial legacy gate reported
success at 185.903 s, but an extra large-course traversal caused ordered
reference error 376.356 px. It is **not** a correct traversal. Strengthened
R-course strict gate also requires maximum forward-only ordered reference
cross-track error <=12 px (48 mm reference-path envelope accounting for
model/reference offsets), in addition to the unchanged actual physical line
mask limit <=6 px (24 mm). The old gate passed 189/194; the stronger gate
passes 188/194, one fresh regression and five new passes versus 184/194.
The stronger gate leaves all earlier strict-pass records for other candidates
unchanged; its Python assertion explicitly tests the extra-lap false pass.
Nominal duration remains 119.903 s; passing chassis-center distance is at
most 5 px (20 mm). Remaining six conditions: footprint1, fresh_15, new_05,
stall_holdout_16/20, entry_holdout_06. Hardware remains untested; this is a
provisional simulator stress matrix, not a physical success probability.
Main and the published application are not promoted. The candidate remains
experimental and is not yet a no-regression promotion.

## R-course marker 4 visibility (2026-12-17)

Host-only experiments; both new switches default to **0**. The existing
`branch_overlap_entry` candidate and production build remain unchanged.
Run the separate comparison:

```sh
python simulation/host/check_route_visibility.py --output simulation/output/visibility_validation --workers 4
```

* `final_dark_blue` = previous overlap-entry candidate + a final blue
  merge guard. After event 8 and stable straight/edge acquisition, a
  persistent dark-blue pair starts at most 2 s / 145 mm of visible-only
  heading correction; no additional speed ramp.
* `arc_visibility` also limits the effective black calibration to the
  saved black plus 25% of the original black-to-white span for ordinary
  edge-following on the large arc after event 2 and before the first blue.
  The original adaptive values still drive upstream route/blue decisions;
  this prevents a partially white sensor reading from becoming an
  artificially zero tracking error. No map coordinates or oracle feed
  firmware. Event 7 alone gets bounded 125 mm / 1.9 s crossing limits,
  300 ms observation gap (crossing bias released during invisibility),
  and 55 dps bias only after 1.1 s with the source edge still visible.
  Ordinary recovery remains enabled; route success still requires both
  existing strict envelopes (physical line <= 6 px, ordered reference
  <= 12 px), all ordered markers and all eight edge events.

Local integrated test (218 cases, including 24 previously generated
compound holdout cases in `route_visibility_holdout.json`):

| Candidate | Strict passes | Nominal duration |
| --- | ---: | ---: |
| final_dark_blue | 212/218 | 119.903 s |
| arc_visibility | 214/218 | 125.802 s |

Among 211 conditions passing both candidates, marker-4 raw both-white frames
within +/-2 s of the ordered closest approach at 10 Hz dropped from
837/8651 (9.68%) to 0/8651 (0%). Median maximum chassis-center-to-line-edge
distance in the same windows decreased from 16.0 to 12.79 mm.
Raw white-level samples are a raster-based visibility proxy, not a
guarantee of real-world recognition or uninterrupted 100 Hz control.
Both candidates remain provisional; `arc_visibility` still regresses
`entry_holdout_01` at event 8 and gains `stall_holdout_16`,
`stall_holdout_20`, `combined_holdout_02`.
Other remaining failures: `footprint1`, `fresh_15`, `new_05`.
The 218 cases are a reused development/recheck matrix, not an independent
measure of real-world reliability. No main-branch deployment or hardware
validation is claimed.

## Physical trial G mode and crossing feedback (2026-12-17)

The normal SPIKE-RT build now offers **G (R-course field test)** in the existing
L/C/D/G/R/B menu. The previous L/R manual boundary modes remain separate.
Choose G with the hub buttons, confirm, then short-press force sensor C to
start/stop. First calibrate in C with the existing calibration workflow,
and confirm correct sensor/motor ports, geometry, wheel direction and
stationary gyro. This is a provisional test, not a competition-ready claim.
The profile is pinned in `route_field_profile.h`; explicit host A/B builds
still use their original R-mode configuration.

Physical edge acquisitions 1,2,5,6,7,8 give a 1175 Hz, 70 ms tone only after
three target-edge observations and a change of acquired side. Logical
partial/merged switches 3/4 do not beep. Use the documented
`SOUND_MANUAL_STOP` speaker mode and service the stop deadline in the
10 ms loop; no deliberate timed sleep is added. Stop a manual tone on
run/task exit. Real CPU/driver jitter and audibility require measurement.
The exported CSV metadata includes the physical crossing count/bitmask,
field mode and final goal advance; ongoing syslog reports each acquisition.

Only after the final edge acquisition and settling, three consecutive RGB/HSV
red observations arm the short 25 mm forward movement at 70 dps, with an
absolute 900 ms timeout, then brake. C stop, invalid-color and motor-error
checks still apply. Actual braking distance, red threshold, motor response
and course dimensions must be checked on a real hub.

The reported black line width of 20 mm is adopted as a working specification
(not verified by official rules). At the existing provisional 4 mm/px scale,
the start line is already five pixels wide, but some straight sections are
four pixels. `prepare_nominal_width_course.py` builds a separate sensitivity
raster: add a 5-pixel nominal disk envelope to black centerlines without
overwriting red/blue, shrinking overlaps or changing the original image.
This is an approximate raster, not a CAD reconstruction or a correction
of the unknown overall dimensions. Evaluate against the original ordered
reference to avoid approving a different route.

```sh
python simulation/host/check_route_field.py --output simulation/output/field_validation --workers 4
```

Local host G-mode results: all runs use the actual default firmware profile
and simulated button selection, with **no external goal force press**.
The final red detector is responsible for stopping. Sound is instrumented
API invocation, not simulated audio.

| Raster | Complete route + six tones + red stop | Nominal red advance |
| --- | ---: | ---: |
| Original | 214/218 | 25.3 mm |
| 20 mm approximate | 195/218 | 25.7 mm |

All 436 runs had properly paired sound start/stop calls; all 409 passes
advanced 25.3–25.7 mm after red confirmation. The original failures remain
the same four as the visibility experiment. The width stress reveals
sensitivity mostly at events 1, 2 and 8 (including a large departure in
one failing run); these runs are not counted as passes. Do not replace
the original raster or claim real-hardware reliability. In nominal L/R
ordinary modes the before/after host motion traces were byte-identical.
