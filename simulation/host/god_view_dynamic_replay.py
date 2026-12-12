"""Replay selected god-view paths through a lagged differential-drive plant.

This is an oracle feed-forward replay, not the firmware controller. It uses the
current host plant's motor time constant and the firmware wheel geometry/speed
limits, then samples the virtual B/D sensors at the dynamically integrated pose.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw

from sensor_sweep import CALIBRATION, firmware_reflection


MOTOR_TAU_S = 0.110773
WHEEL_DIAMETER_MM = 88.0
WHEEL_TRACK_MM = 144.0
NOMINAL_WHEEL_DPS = 185.0
MAX_WHEEL_DPS = 225.0
SENSOR_FORWARD_MM = 35.0


def read_rows(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def sample_sensor(image, x, y, calibration, footprint=3):
    px, py = math.floor(x + 0.5), math.floor(y + 0.5)
    radius = footprint // 2
    channels = [0, 0, 0]
    count = 0
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            sx, sy = px + dx, py + dy
            rgb = image.getpixel((sx, sy)) if 0 <= sx < image.width and 0 <= sy < image.height else (255, 255, 255)
            for channel in range(3):
                channels[channel] += rgb[channel]
            count += 1
    _, raw, normalized = firmware_reflection(channels, count, calibration)
    return raw, normalized


def classify(left, right):
    if left >= 70 and right >= 70:
        return "BOTH_WHITE"
    if left <= 45 and right <= 45:
        return "BOTH_DARK"
    if left <= 45 and right >= 70:
        return "LEFT_DARK_RIGHT_WHITE"
    if right <= 45 and left >= 70:
        return "LEFT_WHITE_RIGHT_DARK"
    return "TRANSITION"


def unwrap_angles(values):
    result = []
    previous = None
    offset = 0.0
    for value in values:
        if previous is not None:
            delta = value - previous
            if delta > math.pi:
                offset -= 2.0 * math.pi
            elif delta < -math.pi:
                offset += 2.0 * math.pi
        result.append(value + offset)
        previous = value
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("oracle_summary")
    parser.add_argument("output_dir")
    parser.add_argument("--nominal-wheel-dps", type=float, default=NOMINAL_WHEEL_DPS)
    args = parser.parse_args()
    if args.nominal_wheel_dps <= 0 or args.nominal_wheel_dps > MAX_WHEEL_DPS:
        parser.error("nominal wheel speed must be in (0, 225] deg/s")
    image = Image.open(args.image).convert("RGB")
    oracle_path = Path(args.oracle_summary)
    output = Path(args.output_dir)
    nominal_wheel_dps = args.nominal_wheel_dps
    output.mkdir(parents=True, exist_ok=True)
    oracle = json.loads(oracle_path.read_text())
    summary = {}
    overview = image.copy()
    draw = ImageDraw.Draw(overview)

    for fixture, selected in oracle["fixtures"].items():
        choice = selected["selected_by_sensor_score"]
        offset = choice["lateral_offset_px"]
        route_name = choice["route_config"]
        csv_name = (
            fixture + "_" + route_name + "_offset_"
            + ("%+.1f" % offset) + "px_oracle.csv"
        )
        ideal_rows = read_rows(oracle_path.parent / csv_name)
        if len(ideal_rows) < 3:
            raise ValueError(f"Not enough oracle samples in {csv_name}")

        ideal_x = [float(row["robot_center_x_px"]) for row in ideal_rows]
        ideal_y = [float(row["robot_center_y_px"]) for row in ideal_rows]
        headings = unwrap_angles([
            math.radians(float(row["heading_image_deg"])) for row in ideal_rows
        ])
        points = list(zip(ideal_x, ideal_y))
        curvature = [0.0] * len(points)
        for i in range(len(points)):
            before = max(0, i - 3)
            after = min(len(points) - 1, i + 3)
            ds_mm = math.hypot(
                points[after][0] - points[before][0],
                points[after][1] - points[before][1],
            ) * oracle["mm_per_px_provisional"]
            if ds_mm > 1e-9:
                curvature[i] = (headings[after] - headings[before]) / ds_mm

        actual_x, actual_y = ideal_x[0], ideal_y[0]
        actual_heading = headings[0]
        left_motor_dps = 0.0
        right_motor_dps = 0.0
        elapsed = 0.0
        records = []
        actual_path = []
        for i in range(len(ideal_rows) - 1):
            next_i = i + 1
            ds_px = math.hypot(ideal_x[next_i] - ideal_x[i],
                               ideal_y[next_i] - ideal_y[i])
            ds_mm = ds_px * oracle["mm_per_px_provisional"]
            wheel_factor = max(
                abs(1.0 - abs(curvature[i]) * WHEEL_TRACK_MM / 2.0),
                abs(1.0 + abs(curvature[i]) * WHEEL_TRACK_MM / 2.0),
            )
            speed_ratio = min(
                1.0, MAX_WHEEL_DPS / max(1e-9, nominal_wheel_dps * wheel_factor))
            chassis_speed_mm_s = (
                nominal_wheel_dps * math.pi * WHEEL_DIAMETER_MM / 360.0
                * speed_ratio
            )
            dt = ds_mm / max(1.0, chassis_speed_mm_s)
            kappa = curvature[i]
            omega_image = chassis_speed_mm_s * kappa
            left_linear = chassis_speed_mm_s + omega_image * WHEEL_TRACK_MM / 2.0
            right_linear = chassis_speed_mm_s - omega_image * WHEEL_TRACK_MM / 2.0
            left_target = left_linear * 360.0 / (math.pi * WHEEL_DIAMETER_MM)
            right_target = right_linear * 360.0 / (math.pi * WHEEL_DIAMETER_MM)
            peak = max(abs(left_target), abs(right_target), 1e-9)
            if peak > MAX_WHEEL_DPS:
                scale = MAX_WHEEL_DPS / peak
                left_target *= scale
                right_target *= scale

            # Exact first-order motor response over this sample interval.
            decay = math.exp(-dt / MOTOR_TAU_S)
            new_left = left_target + (left_motor_dps - left_target) * decay
            new_right = right_target + (right_motor_dps - right_target) * decay
            actual_left = (left_motor_dps + new_left) / 2.0
            actual_right = (right_motor_dps + new_right) / 2.0
            left_motor_dps, right_motor_dps = new_left, new_right

            v_left = actual_left * math.pi * WHEEL_DIAMETER_MM / 360.0
            v_right = actual_right * math.pi * WHEEL_DIAMETER_MM / 360.0
            actual_v = (v_left + v_right) / 2.0
            actual_omega_image = (v_left - v_right) / WHEEL_TRACK_MM
            mid_heading = actual_heading + actual_omega_image * dt / 2.0
            actual_x += actual_v * math.cos(mid_heading) * dt / oracle["mm_per_px_provisional"]
            actual_y += actual_v * math.sin(mid_heading) * dt / oracle["mm_per_px_provisional"]
            actual_heading += actual_omega_image * dt
            elapsed += dt

            # Sensor row is 35 mm forward of the actual chassis reference point.
            forward_px = SENSOR_FORWARD_MM / oracle["mm_per_px_provisional"]
            half_spacing_px = oracle["sensor_spacing_mm_provisional"] / (
                2.0 * oracle["mm_per_px_provisional"])
            fx, fy = math.cos(actual_heading), math.sin(actual_heading)
            nx, ny = fy, -fx
            sensor_x = actual_x + fx * forward_px
            sensor_y = actual_y + fy * forward_px
            left_raw, left_norm = sample_sensor(
                image, sensor_x + nx * half_spacing_px,
                sensor_y + ny * half_spacing_px, CALIBRATION["left"],
                oracle["sensor_footprint_px"])
            right_raw, right_norm = sample_sensor(
                image, sensor_x - nx * half_spacing_px,
                sensor_y - ny * half_spacing_px, CALIBRATION["right"],
                oracle["sensor_footprint_px"])
            ideal = ideal_rows[i]
            error_px = math.hypot(actual_x - ideal_x[i], actual_y - ideal_y[i])
            state = classify(left_norm, right_norm)
            records.append({
                "time_s": round(elapsed, 5),
                "ideal_robot_x_px": ideal_x[i],
                "ideal_robot_y_px": ideal_y[i],
                "actual_robot_x_px": round(actual_x, 4),
                "actual_robot_y_px": round(actual_y, 4),
                "ideal_sensor_D": float(ideal["difference"]),
                "ideal_sensor_S": float(ideal["sum"]),
                "actual_left_raw": left_raw,
                "actual_right_raw": right_raw,
                "actual_left_norm": round(left_norm, 3),
                "actual_right_norm": round(right_norm, 3),
                "actual_D": round(left_norm - right_norm, 3),
                "actual_S": round(left_norm + right_norm, 3),
                "actual_state": state,
                "tracking_error_px": round(error_px, 4),
                "left_motor_target_dps": round(left_target, 3),
                "right_motor_target_dps": round(right_target, 3),
                "left_motor_actual_dps": round(left_motor_dps, 3),
                "right_motor_actual_dps": round(right_motor_dps, 3),
            })
            actual_path.append((actual_x, actual_y))

        errors = [row["tracking_error_px"] for row in records]
        n = max(1, len(records))
        counts = {
            state: sum(row["actual_state"] == state for row in records)
            for state in ("BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
                          "LEFT_WHITE_RIGHT_DARK", "TRANSITION")
        }
        csv_out = output / (fixture + "_dynamic_replay.csv")
        with csv_out.open("w", newline="") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=list(records[0].keys()))
            writer.writeheader()
            writer.writerows(records)

        # Draw ideal chassis path and the lagged chassis trajectory.
        ideal_sensor_path = [
            (float(row["robot_center_x_px"]), float(row["robot_center_y_px"]))
            for row in ideal_rows
        ]
        ideal_points = [(int(round(x)), int(round(y))) for x, y in ideal_sensor_path]
        actual_points = [(int(round(x)), int(round(y))) for x, y in actual_path]
        if len(ideal_points) > 1:
            draw.line(ideal_points, fill=(0, 170, 0), width=2)
        if len(actual_points) > 1:
            draw.line(actual_points, fill=(255, 0, 180), width=2)

        summary[fixture] = {
            "oracle_route_config": route_name,
            "oracle_lateral_offset_px": offset,\n            "nominal_wheel_dps": nominal_wheel_dps,
            "duration_s": round(elapsed, 3),
            "sample_count": len(records),
            "mean_tracking_error_px": round(sum(errors) / n, 3),
            "p95_tracking_error_px": round(sorted(errors)[int(0.95 * (n - 1))], 3),
            "max_tracking_error_px": round(max(errors), 3),
            "actual_sensor_state_counts": counts,
            "actual_both_white_fraction": round(counts["BOTH_WHITE"] / n, 4),
            "actual_transition_fraction": round(counts["TRANSITION"] / n, 4),
            "interpretation": (
                "feed-forward differential-drive replay with first-order motor lag; "
                "not closed-loop firmware execution"
            ),
        }

    (output / "god_view_dynamic_replay_summary.json").write_text(
        json.dumps(summary, indent=2) + chr(10))
    overview.save(output / "god_view_dynamic_replay_overview.png")
    print("GOD VIEW DYNAMIC REPLAY", json.dumps({"nominal_wheel_dps": nominal_wheel_dps, "fixtures": summary}, indent=2))


if __name__ == "__main__":
    main()
