# Experimental spatial line-distance observer, 2026-12-17

This experiment uses **temporary copies of the pinned real-device main firmware** (e7d70c86909f0ef0b026214d0fc62ec1e8077c19) plus the simulation branch's provisional optical model. The main source and production upload binary are unchanged. No route coordinates enter the estimator. It assumes a 20 mm black stripe, 24 mm B/D center spacing and locally alignment with the line (assumed nominal geometry, not a measured sensor footprint). Saved white/black calibration endpoints are the previously reported actual calibration pairs; Gaussian/surround response is based on the user's illustrative graph, not measured spatial data.

## Method

* Predict normalized reflected light from offset using a compact 1 mm LUT. Right is positive; B at -12 mm, D at +12 mm. Search both sides -34..34 mm. The active edge determines target ±12 mm, not the set of plausible offsets.
* Reject symmetric/invalid samples and high best residual. Compute the range of all offsets within the residual tolerance. Accept a point estimate only for narrow same-side ranges (<=6 mm in this discretized model). In other cases, do NOT invent a signed distance. Separately assess whether the entire plausible range is within ±8 mm of the target; this may be sufficient for limited speed increase without having a point estimate.
* Add bounded 25%/50% spatial-error correction to ordinary reflection PID only under low-yaw/curvature black-edge observations, not crossing, settling, branch assist, blue, recovery or opposite edge. Clamp correction difference to ±16 normalized error units. Additional common speed +20/+40 deg/s only within conservative pre-existing route stages/straight distance windows, after 20 consecutive eligible ticks, immediately cancel on lost eligibility, maintain original 225+180 deg/s wheel-command envelope. Existing route event and recovery conditions are unchanged.
* Compare single assumed sigma 3.5 mm with an ensemble of sigma 2.5, 3.5, 4.5 mm. The ensemble returns union of plausible intervals with ±0.5 mm discretization margin. The width is a model-derived hypothesis range, **not** a statistically calibrated confidence interval; unknown sensor geometry, slanted/curved lines, noise, colored coatings and calibration errors can violate it. The exact point estimate is rare in full-route testing. Main deployment needs measured sweeps and actual control timing.

## Reproduce (Python with NumPy, Pillow, OpenCV; C compiler)

```sh
cc -std=c11 -O2 -I simulation/host simulation/host/test_route_distance_observer.c -lm -o /tmp/test_distance && /tmp/test_distance
cc -std=c11 -O2 -I simulation/host simulation/host/test_route_distance_ensemble.c -lm -o /tmp/test_ensemble && /tmp/test_ensemble
python simulation/host/test_distance_observer_noise.py --output output/distance_noise.json
python simulation/host/test_distance_control.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/distance_screen.json --mode screen --configs baseline observe blend025 blend050 blend025_speed20 observe_speed20 observe_speed40 blend050_speed40
python simulation/host/test_distance_control.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/distance_validation.json --mode validate --configs baseline blend025_speed20 blend050_speed40 ensemble025_speed20 ensemble050_speed40
python simulation/host/test_distance_control.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/distance_holdout.json --mode holdout --configs baseline blend050_speed40
```

The simulation unit tests cover ambiguous states, symmetric sign, model-consistency intervals and nonfinite inputs. A separate deterministic noise sweep uses 0.25 mm offsets and 0, 2, 5 normalized reflection units of assumed Gaussian noise; the ensemble reduces false near-edge assertions from 59 to 0 with 2-unit noise across all three optical widths. No empirical noise distribution was available.

638 full closed-loop runs including overlapping screening/validation conditions; see summary JSON for failures and details. Selected simulation-only candidate `blend050_speed40`: 101/102 versus baseline 100/102 in validation (median successful time 101.5 versus 103.0 seconds); 60/60 matched-calibration trials both, median 100.30 versus 102.45 seconds. Fresh 24-condition-per-controller geometry/gain/gyro/offset holdout: both 24/24; medians 102.30 versus 102.95 seconds. The remaining selected-candidate failure is L under wheel skew (L scale .99/R 1.01): all events appeared but the ordered-route envelope failed, so **not** a pass. Baseline failed the same condition and an additional narrow optical initial-offset case. Ensemble candidates had better isolated interval consistency but 100/102 and 99/102 full-route results, respectively; do not promote them automatically. The selected candidate is not ready for direct hardware use.
