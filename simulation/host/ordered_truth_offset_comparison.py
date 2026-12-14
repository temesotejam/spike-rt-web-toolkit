"""Dynamic truth-pose replay comparing centerline, fixed, and sectionwise offsets."""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from competition_route_sensor_oracle import sample_sensor, classify, CALIBRATION

DT = 0.01
TAU = 0.110773
SCALE = 4.0
FORWARD = 35.0
TRACK = 144.0
WHEEL = math.pi * 88 / 360
LIMIT = 225 * WHEEL
OFFSETS = tuple(float(x) for x in range(-4, 5))


def make_profile(count, mode, legs):
    if mode == "centerline":
        return np.zeros(count)
    if mode.startswith("fixed_"):
        value = float(mode.split("_")[1])
        return np.full(count, value)
    profile = np.zeros(count)
    for leg in legs:
        lo = int(leg["start_sample_index"])
        hi = min(count, int(leg["end_sample_index"]) + 1)
        profile[lo:hi] = float(leg["selected_lateral_offset_px"])
    # Ramp between section targets over 40 route samples to avoid an abrupt
    # lateral target jump at a marker.
    if count > 1:
        kernel = np.ones(41, dtype=float) / 41.0
        padded = np.pad(profile, (20, 20), mode="edge")
        profile = np.convolve(padded, kernel, mode="valid")
    return profile


def simulate(image, path, profile, speed, schedule_markers):
    tangent = np.gradient(path, axis=0)
    tangent /= np.maximum(np.linalg.norm(tangent, axis=1)[:, None], 1e-9)
    normal = np.column_stack((tangent[:, 1], -tangent[:, 0]))
    sensor_target = path + profile[:, None] * normal
    heading = math.atan2(tangent[0, 1], tangent[0, 0])
    # Convert the desired sensor-row path to the chassis reference path.
    target = sensor_target * SCALE - FORWARD * tangent
    target_delta = np.diff(target, axis=0)
    target_ds = np.concatenate(([0.0], np.cumsum(
        np.linalg.norm(target_delta, axis=1))))
    target_heading = np.unwrap(np.arctan2(
        np.gradient(target[:, 1]), np.gradient(target[:, 0])))
    target_curvature = np.gradient(target_heading) / np.maximum(
        np.gradient(target_ds), 1e-6)
    pos = target[0].copy()
    vl = vr = 0.0
    index = 0
    records = []
    error = np.array([float("inf"), float("inf")])
    for tick in range(60000):
        forward = np.array([math.cos(heading), math.sin(heading)])
        side = np.array([forward[1], -forward[0]])
        # Advance only through the next sequential chassis-path samples.
        while index + 1 < len(target):
            current_distance = np.linalg.norm(pos - target[index])
            next_distance = np.linalg.norm(pos - target[index + 1])
            if next_distance <= current_distance:
                index += 1
            else:
                break
        cross_track_error = float(np.linalg.norm(pos - target[index]))
        if index == len(target) - 1 and cross_track_error < 5:
            break
        # Pure-pursuit-style lookahead makes the requested speed meaningful.
        # A longer lookahead at higher speed reduces corner cutting.
        lookahead_mm = max(60.0, speed * 0.8)
        lookahead_steps = max(1, int(round(lookahead_mm / SCALE)))
        target_index = min(len(target) - 1, index + lookahead_steps)
        error = target[target_index] - pos
        distance = float(np.linalg.norm(error))
        # Pure-pursuit curvature: kappa = 2*y_local / lookahead_distance^2.
        # The sign convention follows the image-frame yaw used by the plant.
        lateral = float(error @ (-side))
        curvature = abs(float(target_curvature[target_index]))
        wheel_factor = 1.0 + curvature * TRACK / 2.0
        # Limit chassis speed so the outer wheel remains within 225 deg/s.
        v = min(speed, LIMIT / max(wheel_factor, 1e-9))
        omega = 2.0 * v * lateral / max(distance * distance, 1e-9)
        left, right = v + omega * TRACK / 2, v - omega * TRACK / 2
        factor = min(1.0, LIMIT / max(abs(left), abs(right), 1e-9))
        decay = math.exp(-DT / TAU)
        vl = left * factor + (vl - left * factor) * decay
        vr = right * factor + (vr - right * factor) * decay
        yaw = (vl - vr) / TRACK
        pos += (vl + vr) / 2 * DT * np.array([
            math.cos(heading + yaw * DT / 2), math.sin(heading + yaw * DT / 2)])
        heading += yaw * DT
        if tick % 5 == 0:
            forward = np.array([math.cos(heading), math.sin(heading)])
            side = np.array([forward[1], -forward[0]])
            sensor = pos + FORWARD * forward
            _, left_value = sample_sensor(
                image, *((sensor + 12 * side) / SCALE), CALIBRATION["left"])
            _, right_value = sample_sensor(
                image, *((sensor - 12 * side) / SCALE), CALIBRATION["right"])
            records.append({
                "time_s": tick * DT,
                "index": index,
                "x_px": pos[0] / SCALE,
                "y_px": pos[1] / SCALE,
                "sensor_x_px": sensor[0] / SCALE,
                "sensor_y_px": sensor[1] / SCALE,
                "left": left_value,
                "right": right_value,
                "S": left_value + right_value,
                "D": left_value - right_value,
                "state": classify(left_value, right_value),
                "tracking_error_mm": cross_track_error,
                "lookahead_mm": lookahead_mm,
                "commanded_speed_mm_s": v,
                "local_curvature_abs_per_m": curvature * 1000.0,
                "target_offset_px": float(profile[index]),
                "heading_rad": heading,
                "target_index": target_index,
            })
    counts = {
        state: sum(row["state"] == state for row in records)
        for state in ("BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
                      "LEFT_WHITE_RIGHT_DARK", "TRANSITION")
    }
    n = max(1, len(records))
    errors = [row["tracking_error_mm"] for row in records]
    p95_error = float(np.percentile(errors, 95)) if errors else None
    max_error = max(errors) if errors else None
    reached_end = bool(index == len(target) - 1 and cross_track_error < 5)
    marker_matches = [
        (int(item["marker"]), int(item["route_sample_index"]))
        for item in schedule_markers
    ]
    marker_crossings = []
    for marker, sample_index in marker_matches:
        hit = next((row for row in records if row["index"] >= sample_index), None)
        if hit is not None:
            crossing_time = hit["time_s"]
        elif index >= sample_index and reached_end:
            # The final simulation step can terminate between 20 Hz log samples.
            crossing_time = tick * DT
        else:
            crossing_time = None
        if crossing_time is not None:
            marker_crossings.append({
                "marker": marker,
                "route_sample_index": sample_index,
                "time_s": crossing_time,
            })
    ordered_markers_pass = (
        [item["marker"] for item in marker_crossings] == list(range(1, 10))
    )
    leg_metrics = []
    for (marker_a, index_a), (marker_b, index_b) in zip(marker_matches, marker_matches[1:]):
        leg_errors = [
            row["tracking_error_mm"] for row in records
            if index_a <= row["index"] <= index_b
        ]
        leg_metrics.append({
            "leg": f"{marker_a}->{marker_b}",
            "sample_start": index_a,
            "sample_end": index_b,
            "p95_error_mm": float(np.percentile(leg_errors, 95)) if leg_errors else None,
            "max_error_mm": max(leg_errors) if leg_errors else None,
        })
    tracking_quality_pass = bool(
        p95_error is not None and max_error is not None
        and p95_error < 20.0 and max_error < 50.0
    )
    return records, {
        "reached_end": reached_end,
        "ordered_markers_pass": ordered_markers_pass,
        "marker_crossings": marker_crossings,
        "leg_tracking_metrics": leg_metrics,
        "tracking_quality_pass": tracking_quality_pass,
        "completed": bool(reached_end and ordered_markers_pass and tracking_quality_pass),
        "progress_fraction": index / max(1, len(target) - 1),
        "final_error_mm": cross_track_error,
        "duration_s": tick * DT,
        "lookahead_mm": max(60.0, speed * 0.8),
        "requested_speed_mm_s": speed,
        "mean_commanded_speed_mm_s": sum(row["commanded_speed_mm_s"] for row in records) / max(1, len(records)),
        "minimum_commanded_speed_mm_s": min(row["commanded_speed_mm_s"] for row in records) if records else None,
        "sample_count": len(records),
        "state_counts": counts,
        "state_fractions": {k: v / n for k, v in counts.items()},
        "one_dark_one_white_fraction": (
            counts["LEFT_DARK_RIGHT_WHITE"] + counts["LEFT_WHITE_RIGHT_DARK"]) / n,
        "both_white_fraction": counts["BOTH_WHITE"] / n,
        "mean_S": sum(row["S"] for row in records) / n,
        "mean_abs_D": sum(abs(row["D"]) for row in records) / n,
        "mean_tracking_error_mm": sum(errors) / n,
        "p95_tracking_error_mm": p95_error,
        "max_tracking_error_mm": max_error,
    }


def main():
    image = Image.open(sys.argv[1]).convert("RGB")
    route_dir, schedule_path, output = map(Path, sys.argv[2:])
    schedule = json.loads(schedule_path.read_text())
    output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for route_name in ("left_route", "right_route"):
        with (route_dir / (route_name + "_ordered_route.csv")).open() as f:
            path = np.array([
                (float(row["x_px"]), float(row["y_px"]))
                for row in csv.DictReader(f)
            ])
        legs = schedule["routes"][route_name]["legs"]
        modes = ["centerline"] + [f"fixed_{v:+.1f}" for v in OFFSETS if v != 0.0] + ["sectionwise", "sectionwise_original_sign", "geometry_safe"]
        summary[route_name] = {}
        for mode in modes:
            profile = make_profile(len(path), mode, legs)
            if mode == "sectionwise":
                # The sensor oracle's positive normal offset caused the left
                # route's replay path to diverge. Reverse the offset when applying
                # the selected sensor-edge schedule to the chassis trajectory.
                profile = -profile
            if mode == "sectionwise_original_sign":
                # Retain the pre-fix positive-offset behavior as an A/B reference.
                profile = make_profile(len(path), "sectionwise", legs)
            if mode == "geometry_safe":
                # Fixed offsets selected from the completed fixed-offset A/B:
                # left route -1 px, right route +1 px. Raster scale is provisional.
                safe_offset = -1.0 if route_name == "left_route" else 1.0
                profile = np.full(len(path), safe_offset)
            for speed in (60, 100):
                records, metrics = simulate(image, path, profile, speed, schedule["routes"][route_name]["marker_matches"])
                key = f"{mode}_{speed}mms"
                summary[route_name][key] = metrics
                with (output / (route_name + "_" + key + ".csv")).open("w", newline="") as f:
                    writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
                    writer.writeheader()
                    writer.writerows(records)
                overlay = image.copy()
                draw = ImageDraw.Draw(overlay)
                path_tangent = np.gradient(path, axis=0)
                path_tangent /= np.maximum(
                    np.linalg.norm(path_tangent, axis=1)[:, None], 1e-9)
                path_normal = np.column_stack((path_tangent[:, 1], -path_tangent[:, 0]))
                sensor_target = path + profile[:, None] * path_normal
                target_points = [
                    (int(round(x)), int(round(y)))
                    for x, y in sensor_target
                ]
                actual_points = [
                    (int(round(row["sensor_x_px"])), int(round(row["sensor_y_px"])))
                    for row in records
                ]
                if len(target_points) > 1:
                    draw.line(target_points, fill=(0, 170, 0), width=2)
                if len(actual_points) > 1:
                    draw.line(actual_points, fill=(220, 0, 170), width=2)
                for marker in schedule["routes"][route_name]["marker_matches"]:
                    mi = int(marker["route_sample_index"])
                    if 0 <= mi < len(sensor_target):
                        mx, my = sensor_target[mi]
                        draw.ellipse((mx-7, my-7, mx+7, my+7), outline=(220, 35, 35), width=2)
                        draw.text((mx+8, my-8), str(marker["marker"]), fill=(220, 35, 35))
                overlay.save(output / (route_name + "_" + key + ".png"))
    (output / "dynamic_offset_comparison.json").write_text(
        json.dumps(summary, indent=2) + chr(10))
    print("DYNAMIC OFFSET COMPARISON", json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
