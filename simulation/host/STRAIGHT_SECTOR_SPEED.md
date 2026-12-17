# Three straight sectors: speed and stability (2026-12-17)

Selected experimental candidate **straight_lr_guard10_rall**, based on the previous `global_lr_guarded`. Only simulation branch, main firmware unchanged (blob `06e78f6db31a361d09b05da5d617afb1474e05eb`). Offline geometry is provisional at 4 mm/px and 20 mm black-line width.

## Independent speed envelopes

- R first straight: keep original 280–1900 mm window and 350 mm end taper; increase supplementary demand to 315 dps and ceiling to 500 dps (384 mm/s wheel circumference conversion at diameter 88 mm), rise 280 dps/s.
- R middle straight: first observed corner reference, start 180 mm later (old 280), stop extra by 1200 mm (old 1100), taper 400 mm (old 300). Cap 500 dps, supplementary demand 315 dps, rise 280 dps/s. Same existing direct line/rate/recovery/uncertainty gates. No coordinates from host truth.
- L first straight: leave unchanged; aggressive earlier acceleration degraded some later crossings. L middle straight: original speed path preserved, with a limited *additional* boost (max 460 dps / about 353 mm/s) when the first corner was actually detected, 200–1050 mm after it, taper 350 mm, 24 consecutive eligible ticks. Direct visible matched edge contrast >65, low error (<8), low steering/derivative/curvature, low yaw rates and no loss/ambiguity are required. Additional boost disabled when L gyro/encoder disagreement exceeds 10 degrees or filtered yaw-rate residual exceeds 1 dps; this separate conservative latch neither resets the parent speed policy nor changes route states. The nominal matched-edge max middle speed is 348.5 mm/s.
- Both final straight: preserve prior final-corner/blue policies. Add a new acceleration window **after the last observed blue line** (physically recognized, after all route crossings), starts 80 mm after blue, ends 950 mm after blue with 350 mm taper. Direct evidence must persist 20 ticks, low tracking error and steering, low rate. Up to 500 dps wheel command, lower 405 dps ceiling when the parent uncertainty latch is set. Extra demand is proportional to existing headroom, observed confidence, and remaining distance; no blind acceleration. Existing red detection/25 mm stop advance, crossing, route/lap/line/recovery checks all unchanged. The provisional map suggests roughly 1140 mm from end of this blue segment to red; taper leaves margin, not a certified physical dimension.

R reaches up to 384 mm/s, L up to 383.2 mm/s measured in nominal host truth. At 550 dps all-sector tests lost line or crossed incorrectly, and scaling steering ratio / yaw damping did not reliably improve robustness. Unconditional faster speeds in the middle caused L regressions (sometimes much later in the route); use a separate L confidence and odometry gate, not a uniform high-speed setting. The fully validated final-only fallback is `postblue500_early`.

## Nominal straight speed measured across fixed spatial cuts (host truth for evaluation only)

| Sector | L previous mm/s | L selected mm/s | R previous mm/s | R selected mm/s |
| --- | ---: | ---: | ---: | ---: |
| Initial (2000 mm) | 225.8 | 225.8 | 239.9 | 267.6 |
| Middle (L 1160, R 1200 mm) | 153.2 | 166.0 | 151.5 | 169.5 |
| Final (1320 mm) | 139.2 | 193.6 | 153.8 | 172.9 |

Times across cuts: L initial 8.858→8.858 s, middle 7.573→6.989 s, final 9.479→6.818 s; R initial 8.335→7.474 s, middle 7.921→7.078 s, final 8.582→7.635 s. These cuts omit curves/turns and are identical per route between versions. They are not certified absolute field dimensions. Whole-course nominal L **95.602→92.302 s**, R **91.502→89.302 s** (3.3/2.2 s). Peak speed in middle L 255.7→348.5, R 269.3→371.6 mm/s; final L 308.9→383.2, R 310.0→381.9 mm/s. Curve speed remains approximately 76 mm/s.

## Strict validation

Same exact deterministic conditions and strict checker; neither goal nor ordered route, lap count, max line distance or tones relaxed.

| Matrix | Previous L/R | Selected L/R |
|---|---|---|
| Measured envelope | 36/36, 36/36 | 36/36, 36/36 |
| Subtle compound | 36/36, 36/36 | 36/36, 36/36 |
| Mixed placement | 24/24, 24/24 | 24/24, 24/24 |
| Severe R | –, 42/42 | –, 42/42 |
| Previous fresh | 24/24, 24/24 | 24/24, 24/24 |
| Additional unseen | 23/24, 23/24 | 23/24, 24/24 |
| Total excluding nominal | 328/330 | **329/330** |

All previous 282 conditions pass, additionally R unseen5_2 no longer makes extra lap. This is an observed simulation outcome after changed traversal timing, not evidence that the underlying lap-exit controller fault has been permanently fixed. Remaining L unseen2_2 early crossing fails after 22 mm (same as prior). New regression matrix is reused for tuning, not a prospective field success estimate. Measured-envelope median L 96.852→96.202 s, R 94.852→91.652 s. Both nominal runs achieved all ordered markers/events, six crossing tones and red stop.

## Reproduce / export

```bash
python simulation/host/test_straight_sectors.py --suite --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/sector_validation.json --configs straight_lr_guard10_rall --groups nominal measured_envelope subtle mixed start fresh unseen
python simulation/host/emit_straight_sectors_candidate.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output out/sector_candidate --config straight_lr_guard10_rall
python simulation/host/measure_straight_phases.py /path/to/nominal/replay
```

Standalone production-calibration export compiled and linked with host SPIKE stubs; no target SDK build, actual speed/load verification or physical flash. Simulation retains provisional optical and motor models (not fitted to actual high-speed behavior). No main change. Local raster operations used the same OpenCV C API bridge as previous tests. Next: L remaining early crossing and improved straight feedback to sustain high speeds in all sectors, then target hardware tests.
