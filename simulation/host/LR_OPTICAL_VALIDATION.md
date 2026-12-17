# L/R competition firmware optical-sensitivity testing
The firmware is on main, apps/assignments/PID_Line_Tracer_V2_G_Field. This host adapter is isolated from the original G-mode simulator. No course coordinates feed the firmware controller.
 
The existing footprint model samples an integer-pixel, equal-weight window (3×3 at nominal 4 mm/pixel). HOST_OPTICAL_MODEL=1 convolves the course RGB raster with a Gaussian and bilinearly samples subpixels. =2 adds a weak negative surround; this creates an illustrative edge overshoot/undershoot, not a fitted empirical response. HOST_OPTICAL_SIGMA_MM is the spatial standard deviation; HOST_OPTICAL_SURROUND the negative-surround coefficient. Actual sensor response depends on height, motion, material, and sensor optics. Model 0 remains the original square footprint. In model 1/2, sigma supersedes footprint size.
 
Run from a checkout of simulation with the main firmware folder available:
 
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --matrix optical --output output/lr_optical.json
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --matrix all --output output/lr_full.json
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --extra-cases simulation/host/lr_extra_holdout_20261217.json --output output/lr_fresh.json
 
Requires cc, Python with NumPy, Pillow and OpenCV. Reference routes and both rasters are generated from existing simulation data. The nominal 20 mm raster and whole course scale are provisional. Strict pass requires all 8 route events, 6 physical crossing-tone start/stop pairs, one small-loop lap, ordered markers 1–9, maximum distances within existing 6 px actual-line/12 px ordered-envelope limits, and red-goal 25–30 mm advance within 900ms.

## Calibration-informed provisional model (simulation only)

`calibrated_sensor_profiles.json` records six paired white/black calibration endpoints reported in the real-device handoff (2026-12-11, section 5). It does **not** contain measured spatial sweeps. Approximate normalized points transcribed from the user's illustration are used only to choose a coarse optical shape (sigma 3.5 mm, surround coefficient 0.2); the illustration has inverted polarity relative to actual reflected-light output. The shared optical shape is not an independent B/D measurement. The 20 mm nominal width and 4 mm/pixel course scale remain provisional. The linear per-channel RGB mapping is not a real spectral calibration or sensor-rate/noise model. White/black values from a crossing are treated as approximate uniform-endpoint values (the weak surround can go beyond them). The host supports individual B/D endpoints via HOST_SENSOR_B_WHITE, HOST_SENSOR_B_BLACK, HOST_SENSOR_D_WHITE and HOST_SENSOR_D_BLACK.

Run:
```sh
python simulation/host/test_calibrated_sensor_model.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/calibrated_sensor
```

The diagnostic calls the same raster sampler across a synthetic straight 20 mm black strip (0.5 mm sample interval, native 4 mm raster, bilinear interpolation for the optical models). It emits sensor_sweeps.csv. The full-route study compiles the unmodified runtime logic with temporary copies of the six stored calibration defaults to represent each successful calibration (it does not execute the firmware calibration maneuver). It compares matched and fixed historical defaults with both L/R routes, nominal start, lateral ±4 mm, heading ±3 deg; compares box, Gaussian and sigma ±1 mm sensitivity on the default pair; strict metrics use the existing competition harness. The actual firmware source and main are not edited.

2026-12-17 local study with the current main firmware: matched 60/60, fixed defaults 59/60, original box 10/10, Gaussian 10/10, narrower sigma (2.5 mm) 9/10, wider sigma (4.5 mm) 10/10. Both failures were on L at initial crossing confirmation; these are not real-device pass probabilities. Further work: record RGB vs encoder displacement through a perpendicular line crossing for each sensor, use measured curves rather than a sketch, verify colored line/markers and sensor timing, then retest.
