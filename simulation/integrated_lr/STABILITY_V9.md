# V9 — steadier grid heading; keep front safety margins (2026-12-24)

Selected **gain-c-fused:post-v9-wheel70**. No further front speed increase selected: the 260 dps extended first-straight candidate degraded full-route outcomes (10/16 vs 13/16 with the same lean grid candidate), so retain v8 gain-C and the full-width straight cruise. Existing crossing guards, route/lap exits, front fail-safe, and section gains remain intact. V9 only increases wheel heading contribution on steady, common-direction motion in grid controller; both measured wheel speeds >12 mm/s, difference <15 mm/s, encoder/gyro rate disagreement <8 deg/s. At that time wheel 70%, gyro 30%; otherwise wheel 25%/gyro75% when agreeing, gyro-only when disagreeing. Keep existing stationary bias refreshes, scan distances, angular acceptance 0.7°, pulse gates, 4+3 counts, retry limits and geometry.

Same 80 mm forward, 24 mm spacing, nominal 14 mm footprint. Pair each route/condition with V8. Counts are deterministic simulation outcomes, not estimated real-world probability.

| Candidate | Normal full (16) | Held-out full (16) | Total |
|---|---:|---:|---:|
| V8 gain-c-fused:baseline | 13 | 7 | 20 |
| V9 wheel50 | 14 | 8 | 22 |
| V9 wheel70 | 14 | 9 | 23 |
| V9 lean | 13 | 9 | 22 |
| V9 lean70 | 13 | 9 | 22 |

All selected candidates: front 16/16 normal, 12/16 held-out. Four severe 95% color dilution cases fail front. On normal complete/post-result cases, mean retries 6.56→5.38, mean finish time 224.27→217.39s for wheel70. These means include cases with a grid result, not only successes; see CSV. Further waveform centre/gain changes did not improve completion; rejected. Lean alternatives shorten some retry approaches or skip duplicate recalibrations; not selected because user requests margins. Do not infer a speedup in front relative to v8. Other measurement and model uncertainties remain.

Reproduce from this directory:
```
python run_field_suite.py --output /tmp/v9-wheel-screen --profiles lap-gyro-low lap-gyro-high lap-wheel-residual lap-dir85 --candidates gain-c-fused:post-v9-wheel50 gain-c-fused:post-v9-wheel70 --disturbances nominal real_d
python run_field_suite.py --output /tmp/v9-wheel-holdout --profiles lap-gyro-high-inverse lap-wheel-residual-inverse field-branch-holdout lap-dir95 --candidates gain-c-fused:post-v9-wheel50 gain-c-fused:post-v9-wheel70 --disturbances real_a real_d
```
Ported front and post source are separate applications in main commit 814b0d57f69b08054f19bbdc2a81668e726cde0f. Compare host parity by supplying the main apps with --app and --post and candidate ported-v9-fused:baseline; same four L/R x lap-gyro-low x nominal/real_d outcomes, times and margin identical. Simulation handoff is host-only. v9_port_parity.csv gives results. The video uses the real_d pair (L 233.154s, R 225.546s) from the actual ported-source host trajectories, rendered 5x with replay_v9.py. No audio or invented route motion. Cup markers are course locations rather than unlogged cup-body motion. Real hardware tests remain needed.
