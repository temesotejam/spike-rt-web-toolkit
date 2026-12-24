"""Measured L data (one successful run); opt-in plant hypotheses, never route truth.
The recorded calibration is distinct from the observed running dark floor.
The residual includes true yaw, encoder and gyro errors: test several explanations,
not a claim that all of it is gyro noise. R is extrapolation until measured.
"""

PROFILES=("off","field-soft","field-observed","field-inverse","field-noise","field-distance","field-branch-slip","field-branch-slip-inverse","field-vibration","field-low-noise","field-branch-mirror","field-branch-mirror-inverse","field-branch-holdout","field-branch-holdout-inverse","field-chroma-mix","lap-cal","lap-chroma35","lap-chroma55","lap-chroma75","lap-slip","lap-slip-inverse","lap-combined","lap-holdout","lap-chroma90","lap-blackout","lap-combined85","lap-dir45","lap-dir65","lap-dir85","lap-dir95","lap-gyro-low","lap-gyro-high","lap-gyro-high-inverse","lap-wheel-residual","lap-wheel-residual-inverse")
def parameters(profile,disturbance,p,route):
    if profile=="off": return {}
    observed=profile!="field-soft"
    # Common scale far from 1 is a deliberately isolated distance discrepancy
    # sensitivity, not an identified tyre diameter or a measured course size.
    scale=.80 if profile=="field-distance" else 1.
    inverse=profile=="field-inverse"
    drift=.321 if inverse else -.321
    if profile=="lap-gyro-low": drift=-.056
    if profile=="lap-gyro-high": drift=-.33
    if profile=="lap-gyro-high-inverse": drift=.33
    if profile.startswith("lap-wheel-residual"): drift=0.
    cal=("81.6","23.5","73.9","20.1") if route=="L" else ("85.4","26.1","77.1","22.1")
    extra={}
    # Local rolling asymmetry at the first outer-to-arc junction, not fitted to R.
    if profile.startswith("field-branch-slip") and route=="R":
        extra={"HOST_FIELD_BRANCH_X":"996","HOST_FIELD_BRANCH_Y":"525",
               "HOST_FIELD_BRANCH_SLIP":".23" if profile=="field-branch-slip" else "-.23"}
    # Independent mirror and held-out magnitudes/locations; retain original
    # R scenarios exactly. L patch is mirrored, not a measured failure.
    if profile.startswith("field-branch-mirror") and route=="L":
        extra={"HOST_FIELD_BRANCH_X":"62","HOST_FIELD_BRANCH_Y":"525",
               "HOST_FIELD_BRANCH_SLIP":"-.23" if profile=="field-branch-mirror" else ".23"}
    if profile.startswith("field-branch-holdout"):
        sign=1 if route=="R" else -1
        if profile.endswith("inverse"):sign=-sign
        extra={"HOST_FIELD_BRANCH_X":"992" if route=="R" else "66",
               "HOST_FIELD_BRANCH_Y":"514","HOST_FIELD_BRANCH_SLIP":str(sign*.18)}
    if profile=="field-chroma-mix":extra.update(HOST_COLOR_MIX=".18",HOST_LIGHT_TINT=".75")
    if profile.startswith("lap-"):
        if route=="L":cal=("88.8","25.2","83.1","23.5")
        # The blue mark on the small-circle arm, not its large-circle entrance.
        # Location only influences the simulated optics/traction, not control.
        loc=322 if route=="L" else 734
        mag={"lap-chroma35":.35,"lap-chroma55":.55,"lap-chroma75":.75,
             "lap-combined":.48,"lap-holdout":.46,"lap-chroma90":.90,"lap-blackout":.95,"lap-combined85":.85}.get(profile,0.)
        extra.update(HOST_LAP_MIX=str(mag),HOST_LAP_X=str(loc if profile!="lap-holdout" else (318 if route=="L" else 738)),
                     HOST_LAP_Y="430" if profile!="lap-holdout" else "437",HOST_LAP_RADIUS="33" if profile=="lap-blackout" else "27" if profile!="lap-holdout" else "20")
        if profile.startswith("lap-dir"):
            extra.update(HOST_LAP_X="310" if route=="L" else "747",HOST_LAP_Y="438",HOST_LAP_RADIUS="43",
                         HOST_LAP_MIX=str(int(profile[-2:])/100),HOST_LAP_DIRECTION="1" if route=="L" else "-1")
        if profile in ("lap-slip","lap-slip-inverse","lap-combined","lap-holdout","lap-combined85"):
            sign=1 if route=="L" else -1
            if profile=="lap-slip-inverse":sign=-sign
            extra.update(HOST_FIELD_BRANCH_X=str(328 if route=="L" else 728),HOST_FIELD_BRANCH_Y="423",
                         HOST_FIELD_BRANCH_SLIP=str(sign*(.19 if profile=="lap-holdout" else .25)))
    # 42.6 deg over 13.341 m at track 144 mm corresponds to ~0.80%
    # differential travel, if all disagreement were due to encoder geometry.
    # Both signs are hypotheses, not measured wheel radius differences.
    wheel_diff=(.004 if profile=="lap-wheel-residual" else -.004 if profile=="lap-wheel-residual-inverse" else 0.)
    if profile=="field-vibration":extra["HOST_FIELD_GYRO_MOTION_NOISE"]="1"
    if profile=="field-low-noise":extra["HOST_LIGHT_TINT"]=".25"
    return {
        **extra,
        "HOST_FIELD_CALIBRATION":"1",
        **dict(zip(("HOST_FIELD_CAL_BW","HOST_FIELD_CAL_BB","HOST_FIELD_CAL_DW","HOST_FIELD_CAL_DB"),cal)),
        "HOST_SENSOR_B_WHITE":("91" if route=="L" and profile.startswith("lap-") else "80") if observed else cal[0],
        "HOST_SENSOR_D_WHITE":("87" if route=="L" and profile.startswith("lap-") else "76" if route=="L" else "71") if observed else cal[2],
        "HOST_SENSOR_B_BLACK":("5" if route=="L" else "4") if observed else "14",
        "HOST_SENSOR_D_BLACK":"4" if observed else "13",
        "HOST_FIELD_RGB":"1","HOST_FIELD_LIGHT_GAIN":".10" if observed else ".05",
        "HOST_FIELD_MOTOR_RIPPLE":".035" if not profile=="field-noise" else ".055",
        "HOST_GYRO_DRIFT_DPS":str(drift),
        "HOST_GYRO_NOISE_DPS":"7" if profile in ("field-noise","field-vibration") else "1.5" if profile=="field-low-noise" else "3.5",
        "HOST_GYRO_WANDER_DPS":".20",
        "HOST_SPEED_RESPONSE_SCALE":"1.0",
        "HOST_WHEEL_SCALE_L":str(float(p.get("HOST_WHEEL_SCALE_L","1"))*scale*(1+wheel_diff)),
        "HOST_WHEEL_SCALE_R":str(float(p.get("HOST_WHEEL_SCALE_R","1"))*scale*(1-wheel_diff)),
        "HOST_TRACK_SCALE":str(max(.8,float(p.get("HOST_TRACK_SCALE","1"))*scale)),
    }
