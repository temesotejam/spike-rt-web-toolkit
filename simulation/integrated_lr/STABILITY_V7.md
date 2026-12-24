# v7 simulation investigation, 2026-12-24 (not a firmware release)

## User-agreed policy and measured geometry

- Never tune to a narrow timing/distance threshold merely to gain speed. Slow sufficiently before edge changes, junctions and difficult bends; use physical color/edge evidence and retain bounded recovery.
- Accelerate primarily in confidently observed straight sections. Use the full two-sensor lateral detection corridor, smooth correction and gradual return to the required edge before an upcoming corner or branch. Do not assume a symmetric white/white reading means the line is present. Use edge tracking at the required points.
- User reports center of the two adjacent sensors is on the midpoint between drive wheels, and the sensor center is 10 LEGO hole pitches ahead of wheel axis. Interpret 8 mm per pitch as 80 mm (72/88 mm sensitivity). Existing 24 mm lateral center spacing, 20 mm line and 12/14/16 mm footprint hypothesis retained. Prior 55 mm longitudinal assumption is obsolete; the full front-body outline is not measured.
- Red is already contacted at detection. Keep immediate brake, no deliberate extra forward move; retain L/R pivot directions and seven grid crossings.
- Existing main v6 drive control remains unchanged. USB-only fix and deployment are separate. Do not promote any v7 candidates to main until accepted.

## Field logs and uncertainty

L previous completed run: 129.7 s, RED_GOAL, 1297/1297 stored, 6 confirmed crossings. During 129.6 s CSV, IMU 51,840 samples, max IMU interval 4 ms, overruns 0. Encoder vs gyro yaw at t=39.3s: -86.4/-101.9 deg; t=129.6s: -165.9/-208.5 deg; maximum absolute difference 43.5 deg, final -42.6 deg.
L failed run: 114.04 s, LINE_LOST, 1141 stored, 2 confirmed crossings (mask 3). User observed entering a second small-circle lap. Debug includes BRANCH_V6 loop exit unconfirmed; stop. USB output interrupted mid-row t=39.4s; 394 complete CSV rows (0–39.3 s); IMU 15,720 samples, max interval 3 ms, overruns 0. At 39.3 s wheel yaw -91.6, gyro -93.8 deg; abs maximum 2.8 deg, final -2.2 deg. Exit raw RGB/yaw missing; cause not identified.

Previous residual corresponds to ~0.33 deg/s if attributed entirely to gyro drift, or ~0.8% left/right differential travel if attributed entirely to wheel odometry over 13.341 m and 144 mm track. Latest residual ~0.056 deg/s. Neither inference proves the cause; both signs and alternatives are plant hypotheses. Current route heading fuses relative increments 50/50 with validity/fallback, retaining the raw sources for diagnosis. Relative landmark anchoring, physical line evidence, and no position-only edge decisions are required. Do not simply reset control to an assumed global heading.

## Models and comparison

HOST_LAP_*: spatial color dilution on the small-circle return arm, optionally heading dependent, isolated to virtual sensor optics. Local traction perturbations also available. No true position/heading passed to controller. The 85% and 95% directional chroma dilution are deliberately strong synthetic stress cases, NOT measured amounts of ambient light or uniquely identified failure causes. lap-dir95 reproduces old v6 marker sequence 1–2–3–4 and unresolved exit/guard stop (55 mm geometry L/R 6/6 failures). Ordinary profiles use the L/R measured calibration summaries and old gyro/optical assumptions. No field log originals stored.

Candidates in lap_v7.py: reduced curved/junction speeds, earlier lap return cue search, weak-blue evidence conditioned on armed exit, retained color/edge qualification and earlier unresolved-lap guard; lap-width*, lap-corridor*, lap-final-center* add opt-in straight-only use of two-sensor width, smooth transitions and bounded speed. lap-final-center also approaches red at reduced speed on the visible single line, rather than forcing the outdoor-side edge at red. No absolute coordinates are used. All are host-only patches, not flashed firmware.

Previously 55 mm passed on many conditions; necessarily re-evaluate at 80 mm. Both controller and plant mounting are now 80 mm by default in this suite, with explicit independent override. Host accepts 35–95 mm; hardware S-menu deliberately unchanged (35–65) until geometry/control validated. The code's former 65 mm validation/bridge limit had rejected 80 mm before actual grid simulation, so those invalid exploratory outputs are discarded rather than counted as failures/successes.

### Results (strict front and full integrated scoring; no hardware success guarantees)

| Dataset | Front pass | Integrated pass | Notes |
|---|---:|---:|---|
| 80 mm, normal calibration + dir85, v6 | 11/12 | 6/12 | baseline |
| same, lap-margin | 12/12 | 4/12 | reduced curve/branch speed |
| same, lap-width | 12/12 | 3/12 | provisional dual-sensor straight-mode |
| same, lap-corridor | 12/12 | 6/12 | relaxed correction corridor |
| same, lap-final-center | 12/12 | 7/12 | center approach to red, cap near red |
| 80 mm extreme dir95, v6 | 0/6 | 0/6 | stop missing exit |
| 80 mm extreme dir95, lap-margin / lap-width (each) | 2/6 | 1/6 | remaining safe failures: no forced blind switch |
| 72/88 mm, 12/16 mm spots, lap-margin | 46/48 | 16/48 | includes held-out first-branch disturbance |
| same, lap-width | 48/48 | 14/48 | front only improvement; grid NOT robust |
| 80 mm lap-cal/dir65/dir85, lap-margin-slow | 18/18 | 4/18 | slower curve cap |
| same lap-width-fast / lap-width-fast-slow | 18/18 each | 1/18 /2/18 | speed underperformed; not release candidate |
| 80 mm, five gyro-vs-wheel residual scenarios, lap-margin | 29/30 | 10/30 | both signs, old/new estimates |
| same, lap-final-center | 30/30 | 20/30 | latest lower-drift profile 6/6 integrated; stronger errors still expose grid weakness |

At same 12 paired normal/dir85 cases, successful front average: v6 84.56 s (11 successes), lap-margin 94.87 s, lap-width 105.93 s, lap-corridor 104.23 s, lap-final-center 106.83 s. Width-based faster straight control is still a candidate, NOT an achieved net speedup. Front route completion, full integrated success, and physical margin are separate. Full success check includes correct order, all 7 grid crossings, cup clearance, goal body footprint, course white-area envelope and 240 s limit. Longer front geometry exposed provisional outline outside during red pivot in several cases despite nominal 4+3 counts; a centered red approach reduces some failures. Real body outline and field boundaries/true line width remain unmeasured, so do not relax the audit or shrink the geometry just to improve counts. Other failures include grid retries/line not seen, timeout. More work needed before physical deployment.

## Reproducibility

Run in this directory:

    python run_field_suite.py --output /tmp/v7_mount80 --profiles lap-cal lap-dir85 lap-dir95 --candidates firmware:baseline lap-margin:baseline lap-width:baseline --forwards 80 --disturbances nominal real_a real_d
    python run_field_suite.py --output /tmp/v7_mount_sensitivity --profiles lap-cal lap-dir85 field-branch-holdout --candidates lap-margin:baseline lap-width:baseline --forwards 72 88 --footprints 12 16 --disturbances real_a real_d
    python run_field_suite.py --output /tmp/v7_width --profiles lap-cal lap-dir65 lap-dir85 --candidates lap-width-fast:baseline lap-width-fast-slow:baseline lap-margin-slow:baseline --forwards 80 --disturbances nominal real_a real_d
    python run_field_suite.py --output /tmp/v7_corridor --profiles lap-cal lap-dir85 --candidates lap-corridor:baseline lap-corridor-slow:baseline --forwards 80 --disturbances nominal real_a real_d
    python run_field_suite.py --output /tmp/v7_final_center --profiles lap-cal lap-dir85 --candidates lap-final-center:baseline lap-final-center-slow:baseline --forwards 80 --disturbances nominal real_a real_d
    python run_field_suite.py --output /tmp/v7_odom --profiles lap-gyro-low lap-gyro-high lap-gyro-high-inverse lap-wheel-residual lap-wheel-residual-inverse --candidates lap-margin:baseline lap-final-center:baseline --forwards 80 --disturbances nominal real_a real_d

For old 55 mm optical reproduction, use explicit --forwards 55 --profiles lap-dir45 lap-dir65 lap-dir85 lap-dir95 --candidates firmware:baseline.

## Actual USB fix
Main commit 4ee202a2258484ca29a27c85112cc83ba96c6975. Worker task, 32-byte chunks, queue occupancy, bounded cancellation/retry, front 100-row pages and post section exports. Host tested partial writes, full queue, blocked and unreleased worker, retry, CSV rows and post waveform. GitHub workflow 51522448648 build/deploy succeeded. Real hardware/host end-to-end still needs verification. O = queued, not receiver acknowledgment. No drive control changed.
