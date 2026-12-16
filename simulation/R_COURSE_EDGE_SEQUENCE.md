# R-course edge-switch sequence implementation contract

Branch: `simulation`  
Status: isolated, host-tested state-machine module; not yet connected to the production PID loop.

## User-approved event order

Initial selected edge: **OUTER**.

| Event | Trigger | Selected edge after event | Timer origin |
|---|---|---|---|
| 1 | Second initial 90-degree curve has completed | INNER | Start T2 |
| 2 | T2 elapsed | OUTER | — |
| 3 | First blue section is confirmed | INNER | — |
| 4 | First blue section has ended and black is reacquired | OUTER | — |
| 5 | Second blue section has ended and black is reacquired | INNER | Start T6 |
| 6 | T6 elapsed | OUTER | Start T7 |
| 7 | T7 elapsed | INNER | — |
| 8 | Final 90-degree curve has completed | OUTER | Done |

**Correction incorporated:** Event 2 is time-based, not a curve-progress or distance trigger. Events 6 and 7 are also time-based.

## Sensor-event qualification

- Blue entry is true when either B or D is classified BLUE.
- A blue event requires 3 consecutive 10 ms control updates.
- Black reacquisition requires BLUE absent on both sensors and BLACK present on at least one sensor for 3 consecutive updates.
- The second blue entry only arms event 5. It does not switch the selected edge.
- Events are accepted only in their expected sequence state. Early/repeated blue marks cannot advance the sequence.
- The 3-tick qualification reuses the existing firmware's 3-observation stability convention; it is a starting debounce setting, not a measured optimum.

## Timer semantics

- T2 starts at event 1.
- T6 starts at event 5.
- T7 starts at event 6.
- Durations are supplied by the caller. No guessed default durations are embedded.
- Timer comparisons use unsigned 32-bit subtraction and are safe across timer wraparound.

## Separation from steering

This module only selects INNER/OUTER and reports which event fired. It does not issue motor commands and does not replace the continuous B/D line-following PID. The caller must map INNER/OUTER to the existing `active_right_boundary` convention for the selected course orientation and reset/reinitialize PID transient state on a real edge switch.

## Deliberately not implemented yet

Events 1 and 8 require a reliable 90-degree-curve-completion detector. The module accepts qualified one-shot inputs `second_90_complete` and `final_90_complete`; it does not invent thresholds or infer curve completion from a single yaw-rate sample.

Before connecting to the firmware, validate:
1. How the second initial 90-degree curve is identified and confirmed as completed.
2. How the final 90-degree curve is distinguished from earlier turns.
3. The mapping from route INNER/OUTER to `active_right_boundary` on R.
4. That both color sensors' BLUE/BLACK classifications are stable on the actual blue markings.
5. T2/T6/T7 values from simulation and then physical run logs.

The existing line feedback remains active during the sequence. The existing bounded recovery remains the failsafe; there is no open-loop shortcut or unbounded steering pulse.
