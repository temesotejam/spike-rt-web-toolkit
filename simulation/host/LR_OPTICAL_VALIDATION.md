# L/R competition firmware optical-sensitivity testing
The firmware is on main, apps/assignments/PID_Line_Tracer_V2_G_Field. This host adapter is isolated from the original G-mode simulator. No course coordinates feed the firmware controller.
 
The existing footprint model samples an integer-pixel, equal-weight window (3×3 at nominal 4 mm/pixel). HOST_OPTICAL_MODEL=1 convolves the course RGB raster with a Gaussian and bilinearly samples subpixels. =2 adds a weak negative surround; this creates an illustrative edge overshoot/undershoot, not a fitted empirical response. HOST_OPTICAL_SIGMA_MM is the spatial standard deviation; HOST_OPTICAL_SURROUND the negative-surround coefficient. Actual sensor response depends on height, motion, material, and sensor optics. Model 0 remains the original square footprint. In model 1/2, sigma supersedes footprint size.
 
Run from a checkout of simulation with the main firmware folder available:
 
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --matrix optical --output output/lr_optical.json
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --matrix all --output output/lr_full.json
    python simulation/host/check_lr_competition.py --app /path/to/main/apps/assignments/PID_Line_Tracer_V2_G_Field --extra-cases simulation/host/lr_extra_holdout_20261217.json --output output/lr_fresh.json
 
Requires cc, Python with NumPy, Pillow and OpenCV. Reference routes and both rasters are generated from existing simulation data. The nominal 20 mm raster and whole course scale are provisional. Strict pass requires all 8 route events, 6 physical crossing-tone start/stop pairs, one small-loop lap, ordered markers 1–9, maximum distances within existing 6 px actual-line/12 px ordered-envelope limits, and red-goal 25–30 mm advance within 900ms.
