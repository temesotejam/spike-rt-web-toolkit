# Hybrid route-following policy for PID Line Tracer V2

Status: design constraints approved by the user on 2026-12-14. Numerical corridor limits below are provisional simulation gates, not competition-rule interpretations.

## Objective

Use a hybrid controller:

1. Keep the black course line as the physical reference at all times.
2. Use encoder odometry and the known course geometry for predictable progress, branch selection at overlapping/junction sections, curvature preview, and speed scheduling.
3. Keep the two colour sensors active throughout the run. Their line-edge feedback remains the primary correction and safety reference.
4. Never use a free-running open-loop shortcut. A planned command is a bounded feed-forward term that is continuously corrected by line feedback.

The route must remain visibly associated with the course line. A little lateral excursion followed by a prompt return is acceptable; sustained off-line travel or a large shortcut is not.

## Blue-triggered black-line reacquisition proposal (2026-12-15)

The proposed sequence for the small-loop-to-large-loop exit is blue detection followed by a sensor-confirmed black-line reacquisition and edge selection. Blue is the start of a junction procedure, not a command for a long fixed steering pulse.

1. **NORMAL_EDGE_FOLLOW**: track the current black-line edge.
2. **BLUE_TRIGGER**: confirm blue over multiple samples; record sensor identity, odometry, heading, and route progress.
3. **SEEK_BLACK**: use the known local route topology to choose a bounded crossing direction. Keep both colour sensors active and move slowly. Require a debounced black classification on at least one sensor.
4. **IDENTIFY_EDGE**: use the B/D pair to distinguish the two black/white edge patterns. Require a stable asymmetric pattern over multiple samples. Select the edge whose connected continuation leads toward marker 7.
5. **FOLLOW_SELECTED_EDGE**: switch to normal PID tracking of that edge.
6. **FAILSAFE**: if black or the target edge is not reacquired within bounded distance/time, abandon the transition and use existing bounded recovery. Do not continue open-loop.

The first black sample only confirms reaching the stripe; it does not identify the correct edge. Edge selection uses both sensor pattern and route topology. Log state, blue sensor, B/D reflectance and RGB classes, odometry, heading, chosen edge, and raster distance. Test both mirrored routes and accept only exactly one small-loop circuit followed by markers 7, 8, and 9 while remaining on the course marking.

## User clarification: small-loop to large-loop connection

The difficult geometry is specifically the connector between the small loop and the large loop, especially the small-loop exit. Do not treat all course junctions as equally complex.

The intended strategy is boundary selection, not prolonged steering through the junction:
- The route planner knows which physical edge of the black marking continues into the required exit branch.
- Select that edge before entering the ambiguous overlap.
- Keep the same edge-following PID active; do not add repeated blue-marker turns or long open-loop heading holds by default.
- If the selected edge becomes unobservable during the overlap, use a short, bounded transition state and confirm the target edge from stable B/D sensor readings before committing.
- A boundary swap is not an arbitrary toggle. It is allowed only when the robot is geometrically positioned to cross the stripe and the target edge is observed consistently.
- After the connector, return to ordinary tracking of the selected edge.

For the small-loop exit, analyze the local raster topology around the shared junction (left route near (314,460), mirrored right route near (744,460)). Compare both candidate edges and their connected continuations toward marker 7. The correct choice should make the outgoing path unique without circling the small loop again.

Acceptance at this connector:
1. Enter via marker 4 and complete exactly one small-loop circuit through 5 and 6.
2. At the shared junction, select the edge connected to the lower exit toward 7.
3. Reach 7, then 8 and 9 in order.
4. Stay on the physical marking; no long open-loop shortcut or repeated orbit.
5. Report edge mode, transition time/distance, B/D readings, and actual raster distance.

The user's clarification supersedes the broader assumption that every overlap needs active steering. The primary experiment should compare edge identity/selection at the small-loop-to-large-loop connector.

## Controller architecture

- **Line feedback (always on):** retain the existing normalized B/D edge error, PID correction, derivative filtering, and recovery logic.
- **Route feed-forward:** derive desired curvature from the approved ordered path and encoder distance. Add only a bounded curvature feed-forward to the steering command. It must not replace or disable line feedback.
- **Junction state machine:** at a known overlap, choose the intended branch using route progress and/or a confirmed blue marker. Use a short, bounded turn bias to enter the correct branch, then hand control back to ordinary line feedback. Do not infer branch choice from a single noisy colour sample.
- **Speed planner:** preview upcoming curvature from the ordered path. Increase speed on verified straight sections; reduce speed before tight curves, junctions, and uncertain sensor states. Continue to apply the motor speed and steering limits.
- **Line reacquisition:** when the line error grows, reduce speed and prioritize returning to the line. If the line cannot be reacquired within the existing bounded recovery envelope, stop rather than continuing off-course.

## Geometric constraints

Use the ordered course centerline as the reference, not a chord between distant markers.

Provisional simulation gates, to be checked against the actual raster line width and sensor mounting:
- Preferred chassis-center cross-track error: <= 2 px (about 8 mm at the current provisional 4 mm/px scale).
- Normal transient excursion: 2–4 px (8–16 mm), with a smooth return to the line.
- Hard geometric envelope for a planned maneuver: 6 px (24 mm). Do not command a path outside this envelope.
- At junctions, the selected path must remain on the connected course marking and must preserve the ordered marker sequence 1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 8 -> 9.
- A planned path may round a corner smoothly, but may not cut across the inside of a loop or omit a course segment.

These pixel-to-mm values are provisional until the course image scale and physical sensor/chassis geometry are validated together. The simulator should report both chassis-center and sensor-footprint distance from the actual line band.

## Speed policy

- Preserve the existing 225 dps absolute wheel-speed limit.
- Test straight-section increases in controlled steps (e.g. 185 -> 195 -> 205 dps), not as a global speed multiplier.
- Keep lower speeds through tight curves and branch transitions; schedule deceleration before the curve using route curvature rather than waiting for large line error.
- Reject any speed setting that causes sustained cross-track growth, overshoot, line-loss recovery, or marker-order failure.
- Report lap time together with cross-track p95/max, time outside the preferred corridor, line-loss events, and marker order. Lap time alone is not a success metric.

## Required simulation sequence

1. Validate the ordered route overlay against the user-approved course drawing. In particular, verify every consecutive leg at each overlap and loop entrance/exit.
2. Build a route-progress/curvature profile from that validated path. Smooth raster noise without rounding across adjacent branches.
3. Compare pure line feedback, line feedback + curvature feed-forward, and line feedback + bounded junction bias.
4. Sweep straight speed while holding turn/junction speeds conservative.
5. Test left and right mirrored routes independently, then together.
6. Only after the route overlay, marker sequence, corridor metrics, and host compile all pass, consider porting the same bounded logic to the real hub firmware.

## Acceptance criteria

A candidate is not accepted merely because it reaches the goal or compiles. It must:
- follow the correct route and visit markers 1 through 9 in order;
- stay on the course marking, with no sustained large departure;
- return promptly after any small, temporary excursion;
- complete the small loop in the correct direction;
- show no line-loss recovery-limit event;
- improve speed without degrading the geometric and route-order criteria.

The host differential-drive plant and raster are provisional. Passing host simulation is a development gate, not proof of real-hardware performance.

## First closed-loop A/B results (2026-12-14)

- Straight speed 195 dps was tested against the 185 dps baseline. The 195 dps run lost the line on the right route near the early branch; it was rejected and the firmware was restored to 185 dps.
- With the restored 185 dps baseline and the full bounded blue-marker assist, the latest host run visited markers 1->7 on the left route and 1->6 on the right route. Neither route passed the complete 1->9 test.
- Direct distance-to-course-marking measurement was added using the black/blue raster distance transform. Latest results:
  - Left: p95 3.597 px, maximum 4.394 px, fraction >6 px = 0.
  - Right: p95 3.197 px, maximum 4.394 px, fraction >6 px = 0.
  - Fraction >4 px: left 0.53%, right 0.13%.
- This indicates the simulated chassis stayed close to the raster course marking in this run, even though the required route sequence was incomplete.
- The old nearest-route-point cross-track metric is not yet trusted at overlapping loops: local path-index matching can lag or select an inappropriate branch. The raster-distance metric plus ordered marker visits is currently the better pair of checks.
- Current outstanding blocker: the right small-loop exit does not reliably transition from marker 6 to marker 7. Do not increase global speed until that branch is solved.

## Next implementation order

1. Keep 185 dps as the safe baseline.
2. Fix right small-loop exit with a bounded branch-direction/assist-duration A/B, while preserving line feedback.
3. Replace route-index matching with distance-progress-indexed matching for planned-path deviation; keep raster-distance as the hard line-adherence metric.
4. Only then test straight-only speed boosts behind a line-confidence and low-curvature gate.

## Right small-loop exit investigation (2026-12-14)

The host trace showed that the right route does not produce a sixth blue detection before the exit. The last reliably observed blue event is event 5 (B=0, D=1, positive sensor-derived turn), followed by a short white/transition overlap at the junction. Therefore, treating event 6 as the exit was incorrect.

A bounded junction override was tested:
- right route, blue event 5: 250 mm maximum sensor-derived steering assist;
- if both sensors briefly see white or an uninformative transition while that assist is active, hold the last reliable line error and cap forward speed at 75 dps;
- do not suppress the existing recovery limit beyond the active 250 mm assist envelope;
- keep the line sensors active and return to ordinary line feedback as soon as the edge becomes observable.

This eliminated the right-route line-loss event in the 250 mm positive-polarity run, and the chassis remained close to the raster marking (p95 3.197 px, max 4.394 px, no samples >6 px). However, it still did not reach marker 7: it remained on a course marking but selected/held the wrong continuation at the overlap. Thus it is not an accepted route solution.

A/B testing the opposite polarity worsened line adherence (max 9.197 px and 1.6% of samples >6 px) and still missed marker 7. That polarity was rejected; the sensor-derived positive direction was restored.

The remaining issue is branch selection, not general line sensing: the controller must commit to the lower exit branch rather than the adjacent outer continuation, while staying on the physical course line. Do not describe the right route as complete.
