"""Pinned closed-loop R-course A/B validation for calibrated gyro/encoder fusion.

The same firmware configuration is used for every scenario of a candidate.
No route/map coordinates are passed to the controller. Host plant deviations
are provisional stress cases, not measured real-world tolerances.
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

ROOT = Path(__file__).resolve().parents[2]
HOST = Path(__file__).resolve().parent
APP = ROOT / "apps/assignments/PID_Line_Tracer_V2"
COURSE = ROOT / "simulation/course_lines_color.png"
WAYPOINTS = ROOT / "simulation/competition_route_waypoints.json"

BASE = {
    "ROUTE_SEQUENCE_EXPERIMENT": "1", "ROUTE_T2_COLOR_ANCHOR": "1",
    "ROUTE_CROSS_GAP_US": "100000U", "ROUTE_CROSS_BASE_CAP_DPS": "85",
    "ROUTE_T2_BRANCH_BIAS_DPS": "-20.0f", "ROUTE_T2_BRANCH_MAX_US": "350000U",
    "ROUTE_MERGE_34": "0", "ROUTE_SETTLE_US": "200000U",
    "ROUTE_PARTIAL_34": "1", "ROUTE_PARTIAL_BIAS_DPS": "25.0f",
    "ROUTE_PARTIAL_MAX_US": "350000U",
    "BASE_SPEED_STRAIGHT": "185", "BASE_SPEED_TURN": "100",
    "LINE_TRANSITION_MAX_SPEED": "95", "MAX_WHEEL_SPEED": "225",
    "ROUTE_T2_US": "300000U", "ROUTE_T6_US": "3000000U", "ROUTE_T7_US": "2000000U",
    "ROUTE_CORNER_1_TRIGGER_DEG": "90.0f", "ROUTE_CORNER_8_TRIGGER_DEG": "65.0f",
}
REJOIN = dict(BASE, ROUTE_RECOVERY_OPPOSITE_REJOIN="1", ROUTE_LAP_MIN_DEG="300.0f")
YAW_ANCHOR = dict(BASE, ROUTE_LAP_ARM_ON_BLUE="1", ROUTE_LAP_MIN_DEG="280.0f",
                  ROUTE_LAP_MIN_MM="1400.0f")
ADAPTIVE = dict(REJOIN, ROUTE_IMU_HEADING="1", ROUTE_IMU_WEIGHT="0.5f",
                ROUTE_T2_ADAPTIVE_HEADING="1", ROUTE_T7_US="2500000U")
ADAPTIVE_EXIT = dict(ADAPTIVE, ROUTE_LAP_ARM_ON_BLUE="1", ROUTE_LAP_MIN_DEG="250.0f",
                     ROUTE_LAP_MIN_MM="1000.0f", ROUTE_LAP_EXIT_QUALIFY="1")
PARTIAL = dict(ADAPTIVE_EXIT, ROUTE_PARTIAL_FINAL_REJOIN="1")
DISTANCE_EXIT = dict(PARTIAL, ROUTE_DISTANCE_SWITCH="1", ROUTE_LAP_EXIT_LEFT_GATE="1",
                     ROUTE_CORNER_FIRST_REF_MIN_DEG="80.0f")
REACQUIRE = dict(DISTANCE_EXIT, ROUTE_CROSS_SECOND_GAP_US="300000U",
                 ROUTE_CROSS_FINAL_GAP_US="200000U", ROUTE_PARTIAL_MIN_HOLD_US="60000U")
LATE_REJOIN = dict(REACQUIRE, ROUTE_LATE_BRANCH_ASSIST="1", ROUTE_PRE_FINAL_REJOIN="1")
OVERLAP_ENTRY = dict(LATE_REJOIN, ROUTE_OVERLAP_ENTRY_ASSIST="1")
CANDIDATES = {
    "branch_rejoin_encoder": REJOIN,
    "branch_rejoin_fused50": dict(REJOIN, ROUTE_IMU_HEADING="1", ROUTE_IMU_WEIGHT="0.5f"),
    "branch_yaw_anchor_encoder": YAW_ANCHOR,
    "branch_yaw_anchor_fused50": dict(YAW_ANCHOR, ROUTE_IMU_HEADING="1", ROUTE_IMU_WEIGHT="0.5f"),
    "branch_adaptive_heading": ADAPTIVE,
    "branch_adaptive_exit": ADAPTIVE_EXIT,
    "branch_partial_rejoin": PARTIAL,
    "branch_distance_exit": DISTANCE_EXIT,
    "branch_reacquire": REACQUIRE,
    "branch_late_rejoin": LATE_REJOIN,
    "branch_overlap_entry": OVERLAP_ENTRY,
}

GEOMETRY = {
    "nominal": {},
    "lateral_m4": {"HOST_START_LATERAL_MM": "-4"},
    "lateral_p4": {"HOST_START_LATERAL_MM": "4"},
    "heading_m3": {"HOST_START_HEADING_DEG": "-3"},
    "heading_p3": {"HOST_START_HEADING_DEG": "3"},
    "spacing22": {"HOST_SENSOR_CENTER_SPACING_MM": "22"},
    "spacing26": {"HOST_SENSOR_CENTER_SPACING_MM": "26"},
    "footprint1": {"HOST_SENSOR_FOOTPRINT_PX": "1"},
    "footprint5": {"HOST_SENSOR_FOOTPRINT_PX": "5"},
}
HOLDOUT = {}
for name, value in [("m2", "-2"), ("p2", "2"), ("m6", "-6"), ("p6", "6")]:
    HOLDOUT["lateral_" + name] = {"HOST_START_LATERAL_MM": value}
for name, value in [("m1_5", "-1.5"), ("p1_5", "1.5"), ("m5", "-5"), ("p5", "5")]:
    HOLDOUT["heading_" + name] = {"HOST_START_HEADING_DEG": value}
for value in (23, 25):
    HOLDOUT[f"spacing{value}"] = {"HOST_SENSOR_CENTER_SPACING_MM": str(value)}
for lateral in (-4, 4):
    for heading in (-3, 3):
        HOLDOUT[f"combined_{'m4' if lateral < 0 else 'p4'}_{'m3' if heading < 0 else 'p3'}"] = {
            "HOST_START_LATERAL_MM": str(lateral), "HOST_START_HEADING_DEG": str(heading)}
PLANT = {
    "nominal": {},
    "tau_m20": {"HOST_MOTOR_TAU": "0.0886184"},
    "tau_p20": {"HOST_MOTOR_TAU": "0.1329276"},
    "wheel_l_m2": {"HOST_WHEEL_SCALE_L": "0.98"},
    "wheel_r_m2": {"HOST_WHEEL_SCALE_R": "0.98"},
    "wheel_l_p2": {"HOST_WHEEL_SCALE_L": "1.02"},
    "wheel_r_p2": {"HOST_WHEEL_SCALE_R": "1.02"},
    "forward33": {"HOST_SENSOR_FORWARD_MM": "33"},
    "forward37": {"HOST_SENSOR_FORWARD_MM": "37"},
    "rgb_m5": {"HOST_RGB_GAIN": "0.95"},
    "rgb_p5": {"HOST_RGB_GAIN": "1.05"},
}
GYRO = {
    "gyro_bias_p1_5": {"HOST_GYRO_BIAS_DPS": "1.5"},
    "gyro_bias_m1_5": {"HOST_GYRO_BIAS_DPS": "-1.5"},
    "gyro_drift_p0_1": {"HOST_GYRO_DRIFT_DPS": "0.1"},
    "gyro_drift_m0_1": {"HOST_GYRO_DRIFT_DPS": "-0.1"},
    "gyro_dropout_straight": {"HOST_GYRO_DROPOUT_START_S": "12", "HOST_GYRO_DROPOUT_LENGTH_S": "1"},
    "gyro_dropout_corner": {"HOST_GYRO_DROPOUT_START_S": "40", "HOST_GYRO_DROPOUT_LENGTH_S": "0.3"},
    "gyro_dropout_branch": {"HOST_GYRO_DROPOUT_START_S": "47", "HOST_GYRO_DROPOUT_LENGTH_S": "0.5"},
    "gyro_dropout_wheel_l_m2": {"HOST_WHEEL_SCALE_L": "0.98", "HOST_GYRO_DROPOUT_START_S": "40",
                               "HOST_GYRO_DROPOUT_LENGTH_S": "0.3"},
    "gyro_uncalibrated": {"HOST_START_WAIT_US": "200000"},
}
COMPOUND = json.loads((HOST / "route_compound_cases.json").read_text())
MATRICES = {"geometry": GEOMETRY, "extra_geometry": HOLDOUT, "plant": PLANT, "gyro": GYRO,
            "compound_recheck": COMPOUND["recheck"], "compound_holdout": COMPOUND["holdout"]}
FRESH_HOLDOUT = json.loads((HOST / "route_followup_holdout.json").read_text())["cases"]
FRESH_CANDIDATES = ("branch_adaptive_exit", "branch_partial_rejoin", "branch_distance_exit", "branch_reacquire", "branch_late_rejoin", "branch_overlap_entry")
NEW_HOLDOUT = json.loads((HOST / "route_reacquire_holdout.json").read_text())["cases"]
NEW_CANDIDATES = ("branch_adaptive_exit", "branch_distance_exit", "branch_reacquire", "branch_late_rejoin", "branch_overlap_entry")
LATE_HOLDOUT = json.loads((HOST / "route_late_rejoin_holdout.json").read_text())["cases"]
LATE_CANDIDATES = ("branch_reacquire", "branch_late_rejoin", "branch_overlap_entry")
STALL_RECHECK = json.loads((HOST / "route_overlap_stall_recheck.json").read_text())["cases"]
ENTRY_HOLDOUT = json.loads((HOST / "route_overlap_entry_holdout.json").read_text())["cases"]
ENTRY_CANDIDATES = ("branch_late_rejoin", "branch_overlap_entry")
HOST_DEFAULTS = {"HOST_TEST_ROUTE": "right_route", "HOST_START_WAIT_US": "1500000",
                 "HOST_SENSOR_CENTER_SPACING_MM": "24", "HOST_SENSOR_FOOTPRINT_PX": "3",
                 "HOST_START_LATERAL_MM": "0", "HOST_START_HEADING_DEG": "0"}

def strict_r_course_pass(m, events, log):
    """Keep both the physical-line envelope and the ordered route envelope.

    The physical black/blue line mask alone cannot reject an extra lap on
    a different branch. The forward-only reference matcher must also remain
    nearby (12 px tolerance includes reference edge/offset/model error).
    Neither envelope feeds firmware; the original 6 px physical-line limit
    remains authoritative.
    """
    line = m.get("max_distance_to_course_line_px")
    ordered = m.get("max_chassis_cross_track_error_px")
    return bool(m["competition_route_pass"] and events == list(range(1, 9)) and
                "crossing failed" not in log and "distance switch failed" not in log and
                m["host_exit_code"] == 0 and line is not None and 0 <= line <= 6.0 and
                ordered is not None and 0 <= ordered <= 12.0)


def test_strict_r_course_pass():
    m = dict(competition_route_pass=True, host_exit_code=0,
             max_distance_to_course_line_px=5.0, max_chassis_cross_track_error_px=8.0)
    events = list(range(1, 9))
    assert strict_r_course_pass(m, events, "")
    assert not strict_r_course_pass(dict(m, max_chassis_cross_track_error_px=376.356), events, "")
    assert not strict_r_course_pass(dict(m, max_chassis_cross_track_error_px=None), events, "")
    assert not strict_r_course_pass(dict(m, max_distance_to_course_line_px=6.01), events, "")
    assert not strict_r_course_pass(m, events[:-1], "")
    assert not strict_r_course_pass(m, events, "distance switch failed")


def prepare_headers(inc):
    for name in ("kernel.h", "kernel_cfg.h", "t_syslog.h", "syssvc/serial.h",
                 "serial/serial.h", *("spike/pup/" + x + ".h" for x in ("motor", "colorsensor", "forcesensor")),
                 *("spike/hub/" + x + ".h" for x in ("button", "battery", "display", "speaker", "light", "imu"))):
        p = inc / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text('#include "host_spike.h"\n')

def compile_candidate(inc, label, macros):
    obj, exe = inc / (label + ".o"), inc / label
    subprocess.run(["cc", "-std=c11", "-Werror=implicit-function-declaration",
                    *(f"-D{k}={v}" for k, v in macros.items()),
                    "-I", str(inc), "-I", str(HOST), "-I", str(APP),
                    "-c", str(APP / "PID_Line_Tracer_V2.c"), "-o", str(obj)], check=True)
    subprocess.run(["cc", "-std=c11", "-I", str(HOST), str(HOST / "host_spike.c"),
                    str(obj), "-lm", "-o", str(exe)], check=True)
    return exe

def main():
    test_strict_r_course_pass()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "simulation/output/imu_validation")
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    env_base = {k: v for k, v in os.environ.items() if not k.startswith("HOST_")}
    env_base.update(HOST_DEFAULTS)
    scenarios = {}
    for matrix in MATRICES.values():
        for name, values in matrix.items():
            if name in scenarios:
                assert scenarios[name] == values  # nominal is shared, run once
            scenarios[name] = values
    with tempfile.TemporaryDirectory() as tmp:
        inc = Path(tmp)
        prepare_headers(inc)
        for test in ("test_route_heading_fusion", "test_route_branch_assist", "test_route_lap_exit",
                     "test_route_partial_rejoin", "test_route_distance_switch", "test_route_corner_reference",
                     "test_route_cross_reacquire", "test_route_overlap_entry"):
            unit = inc / test
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                            str(HOST / (test + ".c")), "-lm", "-o", str(unit)], check=True)
            subprocess.run([str(unit)], check=True)
        ppm, route_dir = inc / "course.ppm", inc / "ordered_route"
        subprocess.run([sys.executable, str(HOST / "prepare_course.py"), str(COURSE), str(ppm)], check=True)
        subprocess.run([sys.executable, str(HOST / "build_ordered_competition_route.py"),
                        str(COURSE), str(WAYPOINTS), str(route_dir)], check=True)
        executables = {label: compile_candidate(inc, label, macros) for label, macros in CANDIDATES.items()}

        def run(task):
            label, name, perturb = task
            out = output / label / name
            env = dict(env_base, **perturb)
            proc = subprocess.run([sys.executable, str(HOST / "run_ordered_competition.py"),
                                   str(executables[label]), str(ppm), str(COURSE), str(WAYPOINTS),
                                   str(route_dir), str(out)], env=env, capture_output=True, text=True, timeout=420)
            if proc.returncode:
                raise RuntimeError(f"{label}/{name}: {proc.stderr}\n{proc.stdout}")
            m = json.loads((out / "ordered_route_firmware_summary.json").read_text())["right_route"]
            log = (out / "right_route_firmware.log").read_text()
            events = [int(x) for x in re.findall(r"ROUTE event=(\d+)", log)]
            sources = re.findall(r"ROUTE heading source=(\w+)", log)
            strict = strict_r_course_pass(m, events, log)
            return label, name, dict(strict_pass=strict, events=events, heading_sources=sources,
                                     perturbation=perturb, metrics=m)

        results = {name: {} for name in CANDIDATES}
        jobs = [(label, name, perturb) for label in CANDIDATES for name, perturb in scenarios.items()]
        assert not (scenarios.keys() & FRESH_HOLDOUT.keys())
        jobs += [(label, name, perturb) for label in FRESH_CANDIDATES for name, perturb in FRESH_HOLDOUT.items()]
        assert not ((scenarios.keys() | FRESH_HOLDOUT.keys()) & NEW_HOLDOUT.keys())
        jobs += [(label, name, perturb) for label in NEW_CANDIDATES for name, perturb in NEW_HOLDOUT.items()]
        assert not ((scenarios.keys() | FRESH_HOLDOUT.keys() | NEW_HOLDOUT.keys()) & LATE_HOLDOUT.keys())
        jobs += [(label, name, perturb) for label in LATE_CANDIDATES for name, perturb in LATE_HOLDOUT.items()]
        used = scenarios.keys() | FRESH_HOLDOUT.keys() | NEW_HOLDOUT.keys() | LATE_HOLDOUT.keys()
        assert not (used & STALL_RECHECK.keys())
        assert not ((used | STALL_RECHECK.keys()) & ENTRY_HOLDOUT.keys())
        jobs += [(label, name, perturb) for label in ENTRY_CANDIDATES for name, perturb in STALL_RECHECK.items()]
        jobs += [(label, name, perturb) for label in ENTRY_CANDIDATES for name, perturb in ENTRY_HOLDOUT.items()]
        with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
            for label, name, row in pool.map(run, jobs):
                results[label][name] = row
                print("IMU MATRIX", label, name, row["strict_pass"], row["events"],
                      row["heading_sources"], flush=True)

    summary = {}
    for label, rows in results.items():
        summary[label] = {
            matrix_name: {
                "passes": sum(rows[name]["strict_pass"] for name in matrix),
                "cases": len(matrix),
                "failures": [name for name in matrix if not rows[name]["strict_pass"]],
            } for matrix_name, matrix in MATRICES.items()
        }
        for matrix_name, matrix in (("followup_recheck", FRESH_HOLDOUT),
                                    ("reacquire_new_holdout", NEW_HOLDOUT),
                                    ("late_rejoin_holdout", LATE_HOLDOUT),
                                    ("overlap_stall_recheck", STALL_RECHECK),
                                    ("overlap_entry_holdout", ENTRY_HOLDOUT)):
            if matrix.keys() <= rows.keys():
                summary[label][matrix_name] = {
                    "passes": sum(rows[name]["strict_pass"] for name in matrix),
                    "cases": len(matrix),
                    "failures": [name for name in matrix if not rows[name]["strict_pass"]],
                }
    report = dict(host_defaults=HOST_DEFAULTS, candidates=CANDIDATES, summary=summary, results=results)
    (output / "r_course_imu_validation.json").write_text(json.dumps(report, indent=2) + "\n")
    print("R COURSE IMU VALIDATION", json.dumps(summary, indent=2))

    # Explicit regression gates, not a claim of hardware readiness.
    for base, geometry_min, plant_min in (("branch_rejoin", 7, 3), ("branch_yaw_anchor", 6, 8)):
        old, new = base + "_encoder", base + "_fused50"
        assert results[old]["nominal"]["strict_pass"] and results[new]["nominal"]["strict_pass"]
        assert summary[new]["geometry"]["passes"] >= geometry_min
        assert summary[new]["extra_geometry"]["passes"] >= summary[old]["extra_geometry"]["passes"]
        assert summary[new]["plant"]["passes"] >= plant_min
        assert not results[new]["gyro_uncalibrated"]["heading_sources"], "Uncalibrated gyro was used"
        for name in scenarios:
            if name != "gyro_uncalibrated":
                assert "imu_fused" in results[new][name]["heading_sources"], f"Missing calibrated IMU: {new}/{name}"
        for name in PLANT:
            if name.startswith("wheel_"):
                assert results[new][name]["events"][:1] == [1], f"First corner missed: {new}/{name}"

    improved = results["branch_yaw_anchor_fused50"]
    assert summary["branch_yaw_anchor_fused50"]["gyro"]["passes"] == len(GYRO)
    for name in GYRO:
        if name.startswith("gyro_dropout"):
            sources = improved[name]["heading_sources"]
            assert sources == ["imu_fused", "encoder", "imu_fused"], f"Fallback/reacquire regression: {name}"

    # The new candidate is an opt-in simulator experiment, not a promotion.
    best = "branch_adaptive_exit"
    assert results[best]["nominal"]["strict_pass"]
    assert summary[best]["geometry"]["passes"] >= 7
    assert summary[best]["extra_geometry"]["passes"] >= 13
    assert summary[best]["plant"]["passes"] == len(PLANT)
    assert summary[best]["gyro"]["passes"] == len(GYRO)
    assert summary[best]["compound_recheck"]["passes"] >= 12
    assert not results[best]["gyro_uncalibrated"]["heading_sources"]
    for name in scenarios:
        if name != "gyro_uncalibrated":
            assert "imu_fused" in results[best][name]["heading_sources"], f"Missing calibrated IMU: {best}/{name}"
    for name in GYRO:
        if name.startswith("gyro_dropout"):
            assert results[best][name]["heading_sources"] == ["imu_fused", "encoder", "imu_fused"], name
    # The previously reported 74 cases are now a regression set, not an unseen
    # holdout. Enforce preservation of every previously successful case.
    partial = results["branch_partial_rejoin"]
    distance = results["branch_distance_exit"]
    for name in scenarios:
        assert not results[best][name]["strict_pass"] or partial[name]["strict_pass"], name
        assert not partial[name]["strict_pass"] or distance[name]["strict_pass"], name
    assert partial["spacing22"]["strict_pass"]
    assert all(distance[name]["strict_pass"] for name in
               ("combined_00", "combined_04", "unseen_01", "unseen_12"))
    assert sum(distance[name]["strict_pass"] for name in scenarios) >= 70
    assert distance["nominal"]["metrics"]["duration_s"] <= partial["nominal"]["metrics"]["duration_s"]
    assert not distance["gyro_uncalibrated"]["heading_sources"]
    for name in GYRO:
        if name.startswith("gyro_dropout"):
            assert distance[name]["heading_sources"] == ["imu_fused", "encoder", "imu_fused"], name
    # Prior fresh observations are now recheck cases. No pass threshold on
    # new seed 20261220: disclose both improvements and regressions.
    reacquire = results["branch_reacquire"]
    known = scenarios.keys() | FRESH_HOLDOUT.keys()
    for name in known:
        assert not distance[name]["strict_pass"] or reacquire[name]["strict_pass"], name
    assert sum(reacquire[name]["strict_pass"] for name in known) >= 94
    assert all(reacquire[name]["strict_pass"] for name in
               ("combined_01", "combined_11", "fresh_16", "fresh_18"))
    assert reacquire["nominal"]["metrics"]["duration_s"] <= distance["nominal"]["metrics"]["duration_s"]

    # After candidate tuning, the 122 existing cases are regression cases;
    # the independent 24 late-rejoin cases are reported, not used as a gate.
    late = results["branch_late_rejoin"]
    known_late = known | NEW_HOLDOUT.keys()
    for name in known_late:
        assert not reacquire[name]["strict_pass"] or late[name]["strict_pass"], name
    assert sum(late[name]["strict_pass"] for name in known_late) >= 118
    assert all(late[name]["strict_pass"] for name in ("unseen_07", "fresh_21", "new_13", "new_21"))
    assert late["nominal"]["metrics"]["duration_s"] <= reacquire["nominal"]["metrics"]["duration_s"]
    assert not late["gyro_uncalibrated"]["heading_sources"]
    for name in GYRO:
        if name.startswith("gyro_dropout"):
            assert late[name]["heading_sources"] == ["imu_fused", "encoder", "imu_fused"], name

    # The 170 prior conditions were used during candidate search. The new
    # 24 cases are reported separately without a fresh success-count gate.
    overlap = results["branch_overlap_entry"]
    known_overlap = known_late | LATE_HOLDOUT.keys() | STALL_RECHECK.keys()
    for name in known_overlap:
        assert not late[name]["strict_pass"] or overlap[name]["strict_pass"], name
    assert sum(overlap[name]["strict_pass"] for name in known_overlap) >= 165
    assert all(overlap[name]["strict_pass"] for name in ("new_02", "late_holdout_14", "late_holdout_15", "late_holdout_19"))
    assert not overlap["gyro_uncalibrated"]["heading_sources"]
    for name in GYRO:
        if name.startswith("gyro_dropout"):
            assert overlap[name]["heading_sources"] == ["imu_fused", "encoder", "imu_fused"], name

if __name__ == "__main__":
    main()
