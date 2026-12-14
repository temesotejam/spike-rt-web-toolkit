# Hybrid route-following policy for PID Line Tracer V2

Status: design constraints approved by the user on 2026-12-14. Numerical corridor limits below are provisional simulation gates, not competition-rule interpretations.

## Objective

Use a hybrid controller:

1. Keep the black course line as the physical reference at all times.
2. Use encoder odometry and the known course geometry for predictable progress, branch selection at overlapping/junction sections, curvature preview, and speed scheduling.
3. Keep the two colour sensors active throughout the run. Their line-edge feedback remains the primary correction and safety reference.
4. Never use a free-running open-loop shortcut. A planned command is a bounded feed-forward term that is continuously corrected by line feedback.

The route must remain visibly associated with the course line. A little lateral excursion followed by a prompt return is acceptable; sustained off-line travel or a large shortcut is not.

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
