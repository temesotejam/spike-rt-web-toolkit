"""Compare opt-in R-course marker-4 visibility and complete-route correctness.

The raw white test is a host-raster observation; it does NOT prove a real
color sensor reliably detects the line. Keep strict ordered-route and physical
line-distance gates independent of this additional diagnostic.
"""
import argparse
import csv
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import cv2
import numpy as np
from PIL import Image
from check_route_imu import (HOST, COURSE, WAYPOINTS, MATRICES, FRESH_HOLDOUT,
    NEW_HOLDOUT, LATE_HOLDOUT, STALL_RECHECK, ENTRY_HOLDOUT, HOST_DEFAULTS,
    OVERLAP_ENTRY, compile_candidate, prepare_headers, strict_r_course_pass)
import re

CANDIDATES = {
    "final_dark_blue": dict(OVERLAP_ENTRY, ROUTE_FINAL_DARK_BLUE_ASSIST="1"),
    "arc_visibility": dict(OVERLAP_ENTRY, ROUTE_FINAL_DARK_BLUE_ASSIST="1",
                           ROUTE_ARC_VISIBILITY_EXPERIMENT="1"),
}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    args = p.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cases = {}
    for matrix in (*MATRICES.values(), FRESH_HOLDOUT, NEW_HOLDOUT, LATE_HOLDOUT,
                   STALL_RECHECK, ENTRY_HOLDOUT,
                   json.loads((HOST / "route_visibility_holdout.json").read_text())):
        for name, values in matrix.items():
            if name in cases:
                assert cases[name] == values
            cases[name] = values
    rgb = np.asarray(Image.open(COURSE).convert("RGB"))
    mask = np.all(rgb == (0, 0, 0), axis=2) | np.all(rgb == (21, 112, 184), axis=2)
    distance = cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 5)
    start = json.loads(WAYPOINTS.read_text())["routes"]["right_route"][0]
    base_heading = math.radians(start["heading_image_deg"])
    env = {key: v for key, v in os.environ.items() if not key.startswith("HOST_")}
    env.update(HOST_DEFAULTS)

    with tempfile.TemporaryDirectory() as t:
        inc = Path(t)
        prepare_headers(inc)
        ppm, route = inc / "course.ppm", inc / "ordered_route"
        subprocess.run([sys.executable, str(HOST / "prepare_course.py"), str(COURSE), str(ppm)], check=True)
        subprocess.run([sys.executable, str(HOST / "build_ordered_competition_route.py"),
                        str(COURSE), str(WAYPOINTS), str(route)], check=True)
        exe = {k: compile_candidate(inc, k, v) for k, v in CANDIDATES.items()}

        def run(task):
            candidate, name, perturb = task
            dest = out / candidate / name
            proc = subprocess.run([sys.executable, str(HOST / "run_ordered_competition.py"),
                                   str(exe[candidate]), str(ppm), str(COURSE),
                                   str(WAYPOINTS), str(route), str(dest)],
                                  env=dict(env, **perturb), capture_output=True, text=True, timeout=420)
            if proc.returncode:
                raise RuntimeError(f"{candidate}/{name}: {proc.stderr}")
            summary = json.loads((dest / "ordered_route_firmware_summary.json").read_text())["right_route"]
            log = (dest / "right_route_firmware.log").read_text()
            events = [int(q) for q in re.findall(r"ROUTE event=(\d+)", log)]
            row = dict(strict_pass=strict_r_course_pass(summary, events, log), events=events,
                       duration_s=summary["duration_s"],
                       max_course_line_distance_px=summary["max_distance_to_course_line_px"],
                       marker4=None)
            if len(summary["ordered_marker_visits"]) >= 4:
                # Search for the closest marker-4 sample in a bounded interval
                # around its *ordered* hit so later passes cannot skew results.
                hit = summary["ordered_marker_visits"][3]["time_s"]
                sx, sy = start["point_px"]
                lateral = float(perturb.get("HOST_START_LATERAL_MM", 0))
                sx -= math.sin(base_heading) * lateral / 4
                sy += math.cos(base_heading) * lateral / 4
                forward = float(perturb.get("HOST_SENSOR_FORWARD_MM", 35)) / 4
                mx, my = next(x["point_px"] for x in json.loads(WAYPOINTS.read_text())["routes"]["right_route"]
                              if x.get("number") == 4)
                gain = float(perturb.get("HOST_RGB_GAIN", 1))
                wb, wd = [int(round(w * 10.24 * gain)) * 100 // 1024 for w in (82.4, 72.1)]
                samples = []
                with (dest / "right_route_firmware_trace.csv").open() as f:
                    for r in csv.DictReader(f):
                        ts = float(r["time_us"]) / 1e6
                        if abs(ts-hit) > 4:
                            continue
                        x = sx + float(r["x_mm"]) / 4
                        y = sy - float(r["y_mm"]) / 4
                        h = float(r["heading_rad"])
                        sensor_midpoint_distance = math.hypot(x + forward*math.cos(h)-mx,
                                                             y - forward*math.sin(h)-my)
                        both = float(r["sensor_b_reflection"]) >= wb and float(r["sensor_d_reflection"]) >= wd
                        px = min(max(round(x), 0), distance.shape[1]-1)
                        py = min(max(round(y), 0), distance.shape[0]-1)
                        samples.append((ts, sensor_midpoint_distance, both, float(distance[py, px])*4))
                if samples:
                    t0 = min(samples, key=lambda s: s[1])[0]
                    keep = [s for s in samples if abs(s[0]-t0) <= 2.000001]
                    row["marker4"] = dict(samples=len(keep), both_white_samples=sum(s[2] for s in keep),
                                          max_center_line_edge_mm=max(s[3] for s in keep),
                                          mean_center_line_edge_mm=statistics.mean(s[3] for s in keep))
            return candidate, name, row

        results = {k: {} for k in CANDIDATES}
        tasks = [(k, n, d) for k in CANDIDATES for n, d in cases.items()]
        with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
            for k, n, row in pool.map(run, tasks):
                results[k][n] = row
                print(k, n, row["strict_pass"], flush=True)
    old, new = (results[k] for k in CANDIDATES)
    paired = [n for n in cases if old[n]["strict_pass"] and new[n]["strict_pass"]]
    regressions = [n for n in cases if old[n]["strict_pass"] and not new[n]["strict_pass"]]
    gains = [n for n in cases if new[n]["strict_pass"] and not old[n]["strict_pass"]]
    report = dict(candidates=CANDIDATES, cases=cases, results=results,
                  regressions=regressions, gains=gains, paired_pass_count=len(paired))
    (out / "route_visibility_validation.json").write_text(json.dumps(report, indent=2) + "\n")
    for k, rows in results.items():
        marked = [rows[n]["marker4"] for n in paired if rows[n]["marker4"]]
        print(k, sum(d["strict_pass"] for d in rows.values()), "/", len(rows),
              "paired marker4 white samples:", sum(m["both_white_samples"] for m in marked),
              "/", sum(m["samples"] for m in marked),
              "paired median max distance:", statistics.median(m["max_center_line_edge_mm"] for m in marked))
    print("Regressions:", regressions, "Gains:", gains)
    # Allow the one explicitly documented regression, but no additional
    # regressions relative to the baseline on this fixed recheck matrix.
    assert old["nominal"]["strict_pass"] and new["nominal"]["strict_pass"]
    assert set(regressions) <= {"entry_holdout_01"}, regressions
    assert len(gains) >= len(regressions)
    # Candidate deliberately remains opt-in: no claim of regression-free firmware.

if __name__ == "__main__":
    main()
