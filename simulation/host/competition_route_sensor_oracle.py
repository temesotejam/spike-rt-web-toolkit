"""Evaluate sensor observability along the fixed, ordered competition route.

Only the lateral offset is optimized. The route topology and 1->9 waypoint
sequence are immutable in this experiment.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from sensor_sweep import CALIBRATION, firmware_reflection


OFFSETS_PX = tuple(float(x) for x in range(-3, 4))
FOOTPRINT_PX = 3
SPACING_MM = 24.0
MM_PER_PX = 4.0
SENSOR_FORWARD_MM = 35.0


def read_route(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def sample_sensor(image, x, y, calibration):
    px, py = math.floor(x + 0.5), math.floor(y + 0.5)
    channels = [0, 0, 0]
    count = 0
    radius = FOOTPRINT_PX // 2
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            sx, sy = px + dx, py + dy
            rgb = image.getpixel((sx, sy)) if 0 <= sx < image.width and 0 <= sy < image.height else (255,255,255)
            for channel in range(3):
                channels[channel] += rgb[channel]
            count += 1
    _, raw, value = firmware_reflection(channels, count, calibration)
    return raw, value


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


def evaluate(image, track_mask, rows, offset_px):
    records = []
    robust_count = 0
    inside_track_count = 0
    gradients = []
    for i, row in enumerate(rows):
        cx, cy = float(row["x_px"]), float(row["y_px"])
        heading = math.radians(float(row["heading_image_deg"]))
        fx, fy = math.cos(heading), math.sin(heading)
        nx, ny = fy, -fx
        # Ordered route points are the desired sensor-row path on the line.
        # Move the sensor row laterally, then place the chassis 35 mm behind it.
        sensor_x = cx + nx * offset_px
        sensor_y = cy + ny * offset_px
        robot_x = sensor_x - fx * SENSOR_FORWARD_MM / MM_PER_PX
        robot_y = sensor_y - fy * SENSOR_FORWARD_MM / MM_PER_PX
        rx, ry = math.floor(robot_x + 0.5), math.floor(robot_y + 0.5)
        inside_track = (0 <= ry < track_mask.shape[0] and 0 <= rx < track_mask.shape[1] and bool(track_mask[ry, rx]))
        inside_track_count += int(inside_track)
        half = SPACING_MM / (2.0 * MM_PER_PX)
        left_raw, left = sample_sensor(
            image, sensor_x + nx * half, sensor_y + ny * half, CALIBRATION["left"])
        right_raw, right = sample_sensor(
            image, sensor_x - nx * half, sensor_y - ny * half, CALIBRATION["right"])

        perturb_states = []
        perturb_d = []
        for perturb in (-1.0, 1.0):
            _, lp = sample_sensor(
                image, sensor_x + nx * (half + perturb),
                sensor_y + ny * (half + perturb), CALIBRATION["left"])
            _, rp = sample_sensor(
                image, sensor_x - nx * (half - perturb),
                sensor_y - ny * (half - perturb), CALIBRATION["right"])
            perturb_states.append(classify(lp, rp))
            perturb_d.append(lp-rp)

        state = classify(left, right)
        robust = state in ("LEFT_DARK_RIGHT_WHITE", "LEFT_WHITE_RIGHT_DARK") and all(
            p == state for p in perturb_states)
        robust_count += int(robust)
        gradient = abs(perturb_d[1]-perturb_d[0])/2.0
        gradients.append(gradient)
        records.append({
            "sample_index": i,
            "robot_x_px": round(robot_x, 3),
            "robot_y_px": round(robot_y, 3),
            "sensor_row_x_px": round(sensor_x, 3),
            "sensor_row_y_px": round(sensor_y, 3),
            "left_raw": left_raw,
            "right_raw": right_raw,
            "left_norm": round(left, 3),
            "right_norm": round(right, 3),
            "D": round(left-right, 3),
            "S": round(left+right, 3),
            "state": state,
            "state_minus_1px": perturb_states[0],
            "state_plus_1px": perturb_states[1],
            "robust_edge_pm1px": int(robust),
            "D_minus_1px": round(perturb_d[0],3),
            "D_plus_1px": round(perturb_d[1],3),
            "abs_dD_dy_per_px": round(gradient,4),
            "robot_center_inside_track": int(inside_track),
        })

    n = max(1, len(records))
    counts = {name: sum(r["state"] == name for r in records) for name in (
        "BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
        "LEFT_WHITE_RIGHT_DARK", "TRANSITION")}
    fractions = {k: v/n for k,v in counts.items()}
    robust_fraction = robust_count/n
    inside_fraction = inside_track_count/n
    median_gradient = float(np.median(gradients)) if gradients else 0.0
    p10_gradient = float(np.percentile(gradients,10)) if gradients else 0.0
    score = (
        70.0*robust_fraction
        + 0.50*median_gradient
        + 0.70*p10_gradient
        - 45.0*fractions["BOTH_WHITE"]
        - 20.0*fractions["BOTH_DARK"]
        - 20.0*fractions["TRANSITION"]
    )
    return records, {
        "offset_px": offset_px,
        "offset_mm_provisional": round(offset_px*MM_PER_PX, 2),
        "sample_count": len(records),
        "state_counts": counts,
        "state_fractions": {k: round(v,4) for k,v in fractions.items()},
        "robust_edge_fraction_pm1px": round(robust_fraction,4),
        "robot_center_inside_track_fraction_diagnostic_only": round(inside_fraction,4),
        "median_abs_dD_dy_per_px": round(median_gradient,4),
        "p10_abs_dD_dy_per_px": round(p10_gradient,4),
        "score_diagnostic_only": round(score,3),
    }


def main():
    image = Image.open(sys.argv[1]).convert("RGB")
    route_dir = Path(sys.argv[2])
    waypoints = json.loads(Path(sys.argv[3]).read_text())
    output = Path(sys.argv[4])
    output.mkdir(parents=True, exist_ok=True)
    rgb = np.asarray(image)
    track_mask = np.all(rgb == (0,0,0), axis=2) | np.all(rgb == (21,112,184), axis=2)
    overview = image.copy()
    draw = ImageDraw.Draw(overview)
    result = {
        "status": "fixed_competition_sensor_row_route_offset_sweep",
        "route_points_represent": "desired sensor-row centerline; chassis reference trails 35 mm behind",
        "route_order": "1->2->3->4->5->6->7->8->9",
        "fixed_sensor_geometry": {
            "spacing_mm": SPACING_MM,
            "footprint_px": FOOTPRINT_PX,
            "sensor_forward_mm": SENSOR_FORWARD_MM,
            "mm_per_px_provisional": MM_PER_PX,
        },
        "routes": {},
    }

    colors = {
        "BOTH_WHITE": (230, 35, 35),
        "BOTH_DARK": (120, 40, 160),
        "LEFT_DARK_RIGHT_WHITE": (0, 170, 0),
        "LEFT_WHITE_RIGHT_DARK": (0, 120, 230),
        "TRANSITION": (240, 170, 0),
    }
    for route_name in waypoints["routes"]:
        route_rows = read_route(route_dir / f"{route_name}_ordered_route.csv")
        candidates = []
        for offset in OFFSETS_PX:
            records, metrics = evaluate(image, track_mask, route_rows, offset)
            filename = f"{route_name}_offset_{offset:+.1f}px_sensor_trace.csv"
            with (output / filename).open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
                writer.writeheader()
                writer.writerows(records)
            candidates.append({"metrics": metrics, "records": records, "file": filename})
        candidates.sort(key=lambda x: x["metrics"]["score_diagnostic_only"], reverse=True)
        best = candidates[0]
        result["routes"][route_name] = {
            "candidates": [c["metrics"] for c in candidates],
            "selected_offset": best["metrics"]["offset_px"],
            "selected_trace_csv": best["file"],
            "selection_note": "best fixed lateral offset by sensor score; geometric oracle only",
        }
        for record in best["records"]:
            x, y = round(record["robot_x_px"]), round(record["robot_y_px"])
            draw.point((x, y), fill=colors[record["state"]])
        # Add numbered ordered checkpoints from the route definition.
        for item in waypoints["routes"][route_name]:
            if item.get("number") is None:
                continue
            x, y = item["point_px"]
            draw.ellipse((x-9,y-9,x+9,y+9), fill="white", outline=(0,0,0), width=1)
            draw.text((x-3,y-6), str(item["number"]), fill=(0,0,0))

    result["score_definition"] = (
        "70*robust_edge_fraction_pm1px +0.50*median_abs_dD_dy "
        "+0.70*p10_abs_dD_dy -45*BOTH_WHITE_fraction "
        "-20*BOTH_DARK_fraction -20*TRANSITION_fraction"
    )
    (output / "competition_route_sensor_oracle.json").write_text(
        json.dumps(result, indent=2) + chr(10))
    overview.save(output / "competition_route_sensor_oracle.png")
    print("COMPETITION ROUTE SENSOR ORACLE", json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
