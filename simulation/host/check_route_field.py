"""Test the actual default firmware G menu, crossing sound, and red goal.

No external goal force press is injected; the host simulates C only to start
and as a fallback at course timeout. Both raster variants use the original
ordered reference. The nominal-width model is a sensitivity check, not CAD.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

from PIL import Image
import numpy as np
from check_route_imu import (HOST, COURSE, WAYPOINTS, MATRICES, FRESH_HOLDOUT,
    NEW_HOLDOUT, LATE_HOLDOUT, STALL_RECHECK, ENTRY_HOLDOUT, HOST_DEFAULTS,
    compile_candidate, prepare_headers, strict_r_course_pass)
from prepare_nominal_width_course import widen_black

def validate_sound(log):
    # The host stub does not play audio; it records the actual API calls.
    starts, stops, pending = [], [], None
    for m in re.finditer(r"HOST TONE (start_us|stop_us)=(\d+)", log):
        t = int(m[2])
        if m[1] == "start_us":
            if pending is not None:
                return False, []
            starts.append(t)
            pending = t
        else:
            if pending is None or not 0 <= t-pending <= 90000:
                return False, []
            stops.append(t-pending)
            pending = None
    crossings = [int(v) for v in re.findall(r"ROUTE crossing_confirmed event=(\d+)", log)]
    return pending is None and len(starts)==len(stops)==len(crossings), crossings

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    p.add_argument("--nominal-only", action="store_true")
    a = p.parse_args()
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cases = {}
    for matrix in (*MATRICES.values(), FRESH_HOLDOUT, NEW_HOLDOUT, LATE_HOLDOUT,
                   STALL_RECHECK, ENTRY_HOLDOUT,
                   json.loads((HOST/"route_visibility_holdout.json").read_text())):
        for n,d in matrix.items():
            if n in cases:
                assert cases[n] == d
            cases[n] = d
    if a.nominal_only:
        cases = {"nominal": cases["nominal"]}
    env = {k:v for k,v in os.environ.items() if not k.startswith("HOST_")}
    env.update(HOST_DEFAULTS)
    env["HOST_FIELD_MODE"] = "1"
    width20 = out/"course_20mm_nominal.png"
    img, added = widen_black(np.asarray(Image.open(COURSE).convert("RGB")))
    Image.fromarray(img).save(width20)
    rasters = {"original": COURSE, "nominal_20mm": width20}

    with tempfile.TemporaryDirectory() as t:
        inc = Path(t)
        prepare_headers(inc)
        unit = inc/"test_route_field_feedback"
        subprocess.run(["cc","-std=c99","-Wall","-Wextra","-Werror","-pedantic",
                        str(HOST/"test_route_field_feedback.c"),"-lm","-o",str(unit)],check=True)
        subprocess.run([str(unit)],check=True)
        exe = compile_candidate(inc,"field_default",{})
        reference = inc/"reference"
        subprocess.run([sys.executable,str(HOST/"build_ordered_competition_route.py"),
                        str(COURSE),str(WAYPOINTS),str(reference)],check=True)
        ppms = {}
        for k,image in rasters.items():
            ppms[k]=inc/(k+".ppm")
            subprocess.run([sys.executable,str(HOST/"prepare_course.py"),
                            str(image),str(ppms[k])],check=True)

        def run(task):
            k,n,d=task
            dest=out/k/n
            proc=subprocess.run([sys.executable,str(HOST/"run_ordered_competition.py"),str(exe),
                str(ppms[k]),str(rasters[k]),str(WAYPOINTS),str(reference),str(dest)],
                env=dict(env,**d),capture_output=True,text=True,timeout=420)
            if proc.returncode:
                raise RuntimeError(f"{k}/{n}: {proc.stderr}")
            m=json.loads((dest/"ordered_route_firmware_summary.json").read_text())["right_route"]
            log=(dest/"right_route_firmware.log").read_text()
            events=[int(x) for x in re.findall(r"ROUTE event=(\d+)",log)]
            sound,crossings=validate_sound(log)
            goal=re.search(r"FIELD goal stop status=(\w+) travel_mmx10=(-?\d+) elapsed_ms=(\d+)",log)
            goal_ok=bool(goal and goal[1]=="RED_GOAL" and 25<=int(goal[2])/10<=30 and int(goal[3])<900)
            route_ok=strict_r_course_pass(m,events,log)
            ok=route_ok and goal_ok and sound and crossings==[1,2,5,6,7,8]
            return k,n,dict(field_pass=ok,route_pass=route_ok,sound_ok=sound,
                            confirmed_crossings=crossings,events=events,red_goal_ok=goal_ok,
                            goal_status=goal[1] if goal else None,
                            advance_mm=int(goal[2])/10 if goal else None,
                            advance_ms=int(goal[3]) if goal else None,
                            duration_s=m["duration_s"],
                            max_line_distance_px=m["max_distance_to_course_line_px"],
                            max_ordered_distance_px=m["max_chassis_cross_track_error_px"])
        rows={k:{} for k in rasters}
        with ThreadPoolExecutor(max_workers=max(1,a.workers)) as pool:
            for k,n,v in pool.map(run,[(k,n,d) for k in rasters for n,d in cases.items()]):
                rows[k][n]=v
                print("FIELD MATRIX",k,n,v["field_pass"],v["route_pass"],v["goal_status"],flush=True)
    report={"nominal_line_width_mm":20,"provisional_mm_per_px":4,"added_black_pixels":added,
            "cases":cases,"results":rows}
    (out/"field_validation.json").write_text(json.dumps(report,indent=2)+"\n")
    for k,v in rows.items():
        print(k,sum(r["field_pass"] for r in v.values()),"/",len(v),
              "route",sum(r["route_pass"] for r in v.values()),
              "red",sum(r["red_goal_ok"] for r in v.values()),
              "sound",sum(r["sound_ok"] for r in v.values()),
              "failures",[n for n,r in v.items() if not r["field_pass"]])
        assert v["nominal"]["field_pass"]
        assert all(r["sound_ok"] for r in v.values())
if __name__=="__main__":
    main()
