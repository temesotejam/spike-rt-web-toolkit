# R start placement study (2026-12-17)

Correct a **simulation initialization** asymmetry, not a firmware behavior change. Previous host applies the same initial axle offset for both L and R. With a 24 mm center spacing and forward heading down the raster, R starts with B white / D black (82/20 in default calibration); however R selects RIGHT boundary, expecting B black / D white. Take the same heading and designated fore/aft start, place the axle center ~12 mm to the right of the actual stripe center (B on black, D on white). L placement remains unchanged. Real sensor mount and competition start placement constraints must be checked.

For the nominal 20 mm raster, line center at x=569, waypoint x=570 and old initial axle x=573. A **+28 mm shift of historical host origin** (HOST_START_LATERAL_MM=28) yields axle x=566 and B centered on x=569. This is not a recommendation to offset the axle by 28 mm from the stripe. The historical default remains 0 to preserve reproducibility of old tests; explicitly request +28 mm for improved R setup. New HOST_START_FORWARD_MM allows test movement along initial heading with original markers/goal unchanged; never advance beyond the authorized start. +20 mm forward missed the first marker in every screen case at that position; simulator criterion not an external rule interpretation.

Screen: 76 runs (two controllers, lateral -8..44 mm in 4 mm steps, subset with fore/aft changes). Validation: 324 runs (two controllers, placement shifts 0 / +28 / +32, six reported calibration pairs, ±4 mm and ±3 deg and fore/aft perturbations, optical width and wheel/gyro conditions). All 324 passed; on equal 54-case sets, preferred +28 mm:
- current main 101.202 -> 99.952 s median; pre-first-route-event recoveries 227 -> 170.
- temporal025 99.252 -> 98.402 s median; pre-first-route-event recoveries 225 -> 143.
- +32 mm medians 100.602 / 98.852 s; hence +28 mm selected for setup tolerance.
- First three simulated seconds at nominal position: old max absolute heading change 20.46 deg, lateral span 34.65 mm; +28/+32 both 0 in model. This is not measured hardware precision.
No main firmware change. Optical geometry, calibration profile dynamics, and absolute course scale are still provisional.

Reproduce from simulation checkout using current main app:
```sh
python simulation/host/test_r_start_placement.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/r_start_screen.json --mode screen
python simulation/host/test_r_start_placement.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --output output/r_start_validate.json --mode validate --centers 0 28 32
```
