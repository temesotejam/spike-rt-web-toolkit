"""Measured L data (one successful run); opt-in plant hypotheses, never route truth.
The recorded calibration is distinct from the observed running dark floor.
The residual includes true yaw, encoder and gyro errors: test several explanations,
not a claim that all of it is gyro noise. R is extrapolation until measured.
"""

PROFILES=("v10-motor1","v10-motor2","v10-motor3","v10-motor4","v10-motor5","v10-motor6","v10-miss-tint","v10-miss-tint82","v10-miss-tint-late","v10-site1","v10-site2","v10-site3","v10-site4","v10-site5","v10-site6","v10-opp35","v10-opp48","v10-branch48","v10-opt35","v10-opt65","v10-opt85","v10-mix","v10-mix-opp","v10-measured","v10-scale78","v10-scale82","v10-branch-mirror","v10-branch-mirror2","off","field-soft","field-observed","field-inverse","field-noise","field-distance","field-branch-slip","field-branch-slip-inverse","field-vibration","field-low-noise","field-branch-mirror","field-branch-mirror-inverse","field-branch-holdout","field-branch-holdout-inverse","field-chroma-mix","lap-cal","lap-chroma35","lap-chroma55","lap-chroma75","lap-slip","lap-slip-inverse","lap-combined","lap-holdout","lap-chroma90","lap-blackout","lap-combined85","lap-dir45","lap-dir65","lap-dir85","lap-dir95","lap-gyro-low","lap-gyro-high","lap-gyro-high-inverse","lap-wheel-residual","lap-wheel-residual-inverse")
def parameters(profile,disturbance,p,route):
    if profile.startswith("v10-"):
        # V10 L measured stationary calibration/visible white; dark floor from trace.
        # R uses prior measured R calibration and mirrored extrapolation.
        base=parameters("lap-gyro-low",disturbance,p,route)
        cal=(81.3,22.1,79.4,20.8) if route=="L" else (85.4,26.1,77.1,22.1)
        base.update(zip(("HOST_FIELD_CAL_BW","HOST_FIELD_CAL_BB","HOST_FIELD_CAL_DW","HOST_FIELD_CAL_DB"),map(str,cal)))
        base.update(HOST_SENSOR_B_WHITE="85",HOST_SENSOR_D_WHITE="85" if route=="L" else "76",
                    HOST_SENSOR_B_BLACK="5",HOST_SENSOR_D_BLACK="5",
                    HOST_GYRO_DRIFT_DPS="0.0",HOST_GYRO_NOISE_DPS="1.5",
                    HOST_FIELD_MOTOR_RIPPLE=".045",HOST_FIELD_LIGHT_GAIN=".07")
        # Common map/encoder scale discrepancy only: physical wheel diameter/track
        # firmware stays 88/144. No identification of slip versus printed size.
        scale={"v10-scale78":.78,"v10-scale82":.82}.get(profile,1.)
        base["HOST_WHEEL_SCALE_L"]=str(float(p.get("HOST_WHEEL_SCALE_L","1"))*scale)
        base["HOST_WHEEL_SCALE_R"]=str(float(p.get("HOST_WHEEL_SCALE_R","1"))*scale)
        base["HOST_TRACK_SCALE"]=str(float(p.get("HOST_TRACK_SCALE","1"))*scale)
        if profile in ("v10-opp35","v10-opp48","v10-branch48","v10-mix","v10-mix-opp"):
            sign=(-1 if route=="L" else 1)*(-1 if profile in ("v10-opp35","v10-opp48","v10-mix-opp") else 1)
            base.update(HOST_FIELD_BRANCH_X="58" if route=="L" else "1000",
                HOST_FIELD_BRANCH_Y="520",HOST_FIELD_BRANCH_SLIP=str(sign*(.48 if profile.endswith("48") else .35)))
        if profile.startswith("v10-opt") or profile.startswith("v10-mix"):
            base.update(HOST_LAP_X="60" if route=="L" else "998",HOST_LAP_Y="520",HOST_LAP_RADIUS="35",
                HOST_LAP_MIX=str(int(profile[-2:])/100 if profile.startswith("v10-opt") else .55))
        if profile.startswith("v10-motor"):
            n=int(profile[-1]);sign=(-1 if route=="L" else 1)*(-1 if n%2==0 else 1)
            base.update(HOST_FIELD_BRANCH_X="59" if route=="L" else "999",HOST_FIELD_BRANCH_Y="540" if n<=2 else "520",
                        HOST_FIELD_BRANCH_MOTOR=str(sign*(.45 if n<=4 else .6)),HOST_FIELD_BRANCH_RADIUS="42",
                        HOST_BRANCH_TINT="0.8",HOST_BRANCH_TINT_X="58" if route=="L" else "999",
                        HOST_BRANCH_TINT_Y="490",HOST_BRANCH_TINT_RADIUS="17")
            for k in ("HOST_WHEEL_SCALE_L","HOST_WHEEL_SCALE_R","HOST_TRACK_SCALE"):
                base[k]=str(float(base[k])*.82)
        if profile.startswith("v10-miss-tint"):
            base=parameters("v10-site5" if profile.endswith("82") else "v10-site1",disturbance,p,route)
            base.update(HOST_BRANCH_TINT="0.8",HOST_BRANCH_TINT_X="58" if route=="L" else "999",
                        HOST_BRANCH_TINT_Y="465" if profile.endswith("late") else "490",HOST_BRANCH_TINT_RADIUS="17")
        if profile.startswith("v10-site"):
            n=int(profile[-1]);sgn=(-1 if route=="L" else 1)*(-1 if n%2==0 else 1)
            base.update(HOST_FIELD_BRANCH_X="60" if route=="L" else "998",
                         HOST_FIELD_BRANCH_Y=str({1:550,2:550,3:500,4:500,5:530,6:530}[n]),
                         HOST_FIELD_BRANCH_SLIP=str(sgn*.48),HOST_FIELD_BRANCH_RADIUS="48")
            if n>=5:
                for k in ("HOST_WHEEL_SCALE_L","HOST_WHEEL_SCALE_R","HOST_TRACK_SCALE"):
                    base[k]=str(float(base[k])*.82)
        if profile.startswith("v10-branch-mirror"):
            base.update(HOST_FIELD_BRANCH_X="62" if route=="L" else "996",
                        HOST_FIELD_BRANCH_Y="525",HOST_FIELD_BRANCH_SLIP=str((-1 if route=="L" else 1)*(.35 if profile.endswith("2") else .20)))
        return base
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
