"""God-view oracle: plan raster paths, then measure the real modeled sensor pair.

This is an offline design oracle, not an executable robot controller. It plans
on the known course raster and records what the existing virtual B/D sensor
geometry would observe along each candidate path.
"""
import argparse
import csv
import heapq
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

from sensor_sweep import CALIBRATION, firmware_reflection, sample_rgb


NEIGHBORS = (
    (-1, -1, math.sqrt(2)), (0, -1, 1.0), (1, -1, math.sqrt(2)),
    (-1, 0, 1.0),                         (1, 0, 1.0),
    (-1, 1, math.sqrt(2)),  (0, 1, 1.0),  (1, 1, math.sqrt(2)),
)
CONFIGS = (
    {"name": "centerline", "edge_weight": 1.5, "blue_penalty": 1.0},
    {"name": "edge_tolerant", "edge_weight": 0.25, "blue_penalty": 1.0},
    {"name": "blue_cautious", "edge_weight": 1.5, "blue_penalty": 5.0},
)


def nearest_traversable(mask, point, radius=30):
    x, y = map(int, point)
    if 0 <= x < mask.shape[1] and 0 <= y < mask.shape[0] and mask[y, x]:
        return (x, y)
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            px, py = x + dx, y + dy
            if 0 <= px < mask.shape[1] and 0 <= py < mask.shape[0] and mask[py, px]:
                d2 = dx * dx + dy * dy
                if best is None or d2 < best[0]:
                    best = (d2, px, py)
    if best is None:
        raise ValueError(f"No track pixel within {radius}px of {point}")
    return best[1], best[2]


def astar(mask, distance, blue, start, goal, edge_weight, blue_penalty):
    height, width = mask.shape
    sx, sy = start
    gx, gy = goal
    start_index = sy * width + sx
    goal_index = gy * width + gx
    queue = [(math.hypot(gx - sx, gy - sy), 0.0, start_index)]
    costs = {start_index: 0.0}
    parent = {}
    while queue:
        _, current_cost, index = heapq.heappop(queue)
        if current_cost != costs.get(index):
            continue
        if index == goal_index:
            break
        x, y = index % width, index // width
        for dx, dy, step in NEIGHBORS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= width or ny < 0 or ny >= height or not mask[ny, nx]:
                continue
            clearance = max(0.5, float(distance[ny, nx]))
            edge_cost = edge_weight / clearance
            color_cost = blue_penalty if blue[ny, nx] else 0.0
            next_cost = current_cost + step * (1.0 + edge_cost + color_cost)
            next_index = ny * width + nx
            if next_cost < costs.get(next_index, float("inf")):
                costs[next_index] = next_cost
                parent[next_index] = index
                heuristic = math.hypot(gx - nx, gy - ny)
                heapq.heappush(queue, (next_cost + heuristic, next_cost, next_index))
    if goal_index not in costs:
        raise ValueError(f"No raster route from {start} to {goal}")
    route = []
    cursor = goal_index
    while cursor != start_index:
        route.append((cursor % width, cursor // width))
        cursor = parent[cursor]
    route.append(start)
    route.reverse()
    return route, costs[goal_index]


def smooth_route(route, radius=3):
    points = np.asarray(route, dtype=float)
    if len(points) < 7:
        return points
    # Smooth only interior points. The small window reduces pixel-grid
    # stair-stepping while preserving endpoints and broad route topology.
    smoothed = points.copy()
    for i in range(radius, len(points) - radius):
        smoothed[i] = np.mean(points[i - radius:i + radius + 1], axis=0)
    return smoothed


def resample_route(points, spacing_px=1.0):
    delta = np.diff(points, axis=0)
    lengths = np.hypot(delta[:, 0], delta[:, 1])
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    total = cumulative[-1]
    if total <= 0:
        raise ValueError("Zero-length oracle route")
    samples = np.arange(0.0, total, spacing_px)
    if len(samples) == 0 or samples[-1] < total:
        samples = np.append(samples, total)
    x = np.interp(samples, cumulative, points[:, 0])
    y = np.interp(samples, cumulative, points[:, 1])
    return np.column_stack((x, y)), total


def sample_patch(image, x, y, footprint):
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
    return channels, count


def sensor_value(image, x, y, calibration, footprint):
    channels, count = sample_patch(image, x, y, footprint)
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


def path_kinematics(points, headings, mm_per_px):
    """Estimate curvature and wheel-speed feasibility from current firmware limits."""
    heading_values = np.unwrap(np.asarray(headings, dtype=float))
    curvature = np.zeros(len(points), dtype=float)
    for i in range(len(points)):
        before = max(0, i - 1)
        after = min(len(points) - 1, i + 1)
        if after == before:
            continue
        ds_mm = math.hypot(
            points[after][0] - points[before][0],
            points[after][1] - points[before][1],
        ) * mm_per_px
        if ds_mm > 1e-9:
            curvature[i] = abs(
                heading_values[after] - heading_values[before]) / ds_mm

    wheel_track_mm = 144.0
    wheel_diameter_mm = 88.0
    nominal_wheel_dps = 185.0
    max_wheel_dps = 225.0
    wheel_factor = np.maximum(
        np.abs(1.0 - curvature * wheel_track_mm / 2.0),
        np.abs(1.0 + curvature * wheel_track_mm / 2.0),
    )
    speed_ratio = np.minimum(
        1.0, max_wheel_dps / np.maximum(1e-9, nominal_wheel_dps * wheel_factor))
    estimated_outer_dps = nominal_wheel_dps * wheel_factor * speed_ratio
    max_curvature = float(np.max(curvature)) if len(curvature) else 0.0
    return {
        "curvature_rad_per_m": curvature * 1000.0,
        "speed_ratio": speed_ratio,
        "estimated_outer_wheel_dps": estimated_outer_dps,
        "max_curvature_rad_per_m": max_curvature * 1000.0,
        "minimum_turn_radius_mm": None if max_curvature < 1e-12 else 1.0 / max_curvature,
        "minimum_speed_ratio_to_respect_wheel_limit": float(np.min(speed_ratio)) if len(speed_ratio) else 1.0,
        "maximum_estimated_wheel_dps": float(np.max(estimated_outer_dps)) if len(estimated_outer_dps) else 0.0,
        "wheel_limit_dps": max_wheel_dps,
        "nominal_straight_wheel_dps": nominal_wheel_dps,
    }


def evaluate_candidate(image, points, footprint, spacing_mm, mm_per_px):
    half_px = spacing_mm / (2.0 * mm_per_px)
    forward_px = 35.0 / mm_per_px
    rows = []
    d_values = []
    lateral_gradients = []\n    headings = []
    for i, (cx, cy) in enumerate(points):
        before = points[max(0, i - 2)]
        after = points[min(len(points) - 1, i + 2)]
        dx, dy = after[0] - before[0], after[1] - before[1]
        norm = math.hypot(dx, dy)
        if norm < 1e-9:
            continue
        fx, fy = dx / norm, dy / norm\n        headings.append(math.atan2(fy, fx))
        # Left side in image coordinates, consistent with the B-side normal.
        nx, ny = fy, -fx
        # The planned raster route is the desired sensor-row path.
        # The chassis reference point trails it by the sensor-forward offset.
        sensor_x, sensor_y = cx, cy
        robot_x, robot_y = cx - fx * forward_px, cy - fy * forward_px
        left_raw, left = sensor_value(
            image, sensor_x + nx * half_px, sensor_y + ny * half_px,
            CALIBRATION["left"], footprint)
        right_raw, right = sensor_value(
            image, sensor_x - nx * half_px, sensor_y - ny * half_px,
            CALIBRATION["right"], footprint)
        # Test local observability and edge-state stability under +/-1 px
        # lateral perturbations (4 mm at the provisional raster scale).
        _, left_plus = sensor_value(
            image, sensor_x + nx * (half_px + 1), sensor_y + ny * (half_px + 1),
            CALIBRATION['left'], footprint)
        _, right_plus = sensor_value(
            image, sensor_x - nx * (half_px - 1), sensor_y - ny * (half_px - 1),
            CALIBRATION['right'], footprint)
        _, left_minus = sensor_value(
            image, sensor_x + nx * (half_px - 1), sensor_y + ny * (half_px - 1),
            CALIBRATION['left'], footprint)
        _, right_minus = sensor_value(
            image, sensor_x - nx * (half_px + 1), sensor_y - ny * (half_px + 1),
            CALIBRATION['right'], footprint)
        d_plus = left_plus - right_plus
        d_minus = left_minus - right_minus
        gradient = abs(d_plus - d_minus) / 2.0
        lateral_gradients.append(gradient)
        difference = left - right
        d_values.append(difference)
        base_state = classify(left, right)
        plus_state = classify(left_plus, right_plus)
        minus_state = classify(left_minus, right_minus)
        edge_states = ('LEFT_DARK_RIGHT_WHITE', 'LEFT_WHITE_RIGHT_DARK')
        robust_edge = base_state in edge_states and plus_state == base_state and minus_state == base_state
        if base_state == 'LEFT_DARK_RIGHT_WHITE':
            threshold_margin = min(45.0 - left, right - 70.0)
        elif base_state == 'LEFT_WHITE_RIGHT_DARK':
            threshold_margin = min(left - 70.0, 45.0 - right)
        else:
            threshold_margin = 0.0
        rows.append({
            'sample_index': i,
            'robot_center_x_px': round(robot_x, 3),
            'robot_center_y_px': round(robot_y, 3),
            'sensor_row_x_px': round(sensor_x, 3),
            'sensor_row_y_px': round(sensor_y, 3),
            'heading_image_deg': round(math.degrees(math.atan2(fy, fx)), 3),
            'left_raw': left_raw,
            'right_raw': right_raw,
            'left_norm': round(left, 3),
            'right_norm': round(right, 3),
            'difference': round(difference, 3),
            'sum': round(left + right, 3),
            'state': base_state,
            'state_plus_1px': plus_state,
            'state_minus_1px': minus_state,
            'robust_edge_under_pm1px': int(robust_edge),
            'threshold_margin': round(threshold_margin, 3),
            'lateral_observability_per_px': round(gradient, 4),
        })
    kinematics = path_kinematics(points[:len(rows)], headings[:len(rows)], mm_per_px)
    for row, curvature, speed_ratio, outer_dps in zip(
        rows,
        kinematics["curvature_rad_per_m"],
        kinematics["speed_ratio"],
        kinematics["estimated_outer_wheel_dps"],
    ):
        row["curvature_abs_rad_per_m"] = round(float(curvature), 4)
        row["nominal_speed_ratio_cap"] = round(float(speed_ratio), 4)
        row["estimated_outer_wheel_dps"] = round(float(outer_dps), 3)

    counts = {}
    for label in ("BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
                  "LEFT_WHITE_RIGHT_DARK", "TRANSITION"):
        counts[label] = sum(row["state"] == label for row in rows)
    n = max(1, len(rows))
    fractions = {key: value / n for key, value in counts.items()}
    median_gradient = float(np.median(lateral_gradients)) if lateral_gradients else 0.0
    p10_gradient = float(np.percentile(lateral_gradients, 10)) if lateral_gradients else 0.0
    robust_fraction = sum(row["robust_edge_under_pm1px"] for row in rows) / n
    edge_margins = [row["threshold_margin"] for row in rows if row["state"] in (
        "LEFT_DARK_RIGHT_WHITE", "LEFT_WHITE_RIGHT_DARK")]
    median_margin = float(np.median(edge_margins)) if edge_margins else 0.0\n    min_speed_ratio = kinematics["minimum_speed_ratio_to_respect_wheel_limit"]
    # Diagnostic ranking emphasizes stable one-dark/one-white readings,
    # useful lateral sensitivity, and distance from the classification thresholds.
    score = (
        80.0 * robust_fraction
        + 0.35 * median_gradient
        + 0.60 * p10_gradient
        + 0.40 * median_margin\n        + 10.0 * min_speed_ratio
        - 30.0 * fractions["BOTH_WHITE"]
        - 25.0 * fractions["BOTH_DARK"]
        - 20.0 * fractions["TRANSITION"]
    )
    return rows, {
        "sample_count": len(rows),
        "state_counts": counts,
        "state_fractions": {k: round(v, 4) for k, v in fractions.items()},
        "median_abs_dD_dy_per_px": round(median_gradient, 4),
        "p10_abs_dD_dy_per_px": round(p10_gradient, 4),
        "robust_edge_fraction_under_pm1px": round(robust_fraction, 4),
        "median_edge_threshold_margin": round(median_margin, 3),\n        "max_curvature_rad_per_m": round(kinematics["max_curvature_rad_per_m"], 4),\n        "minimum_turn_radius_mm": None if kinematics["minimum_turn_radius_mm"] is None else round(kinematics["minimum_turn_radius_mm"], 2),\n        "minimum_speed_ratio_to_respect_wheel_limit": round(min_speed_ratio, 4),\n        "maximum_estimated_wheel_dps": round(kinematics["maximum_estimated_wheel_dps"], 3),
        "sensor_observability_score_diagnostic_only": round(score, 3),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("fixtures_json")
    parser.add_argument("output_dir")
    parser.add_argument("--mm-per-px", type=float, default=4.0)
    parser.add_argument("--sensor-spacing-mm", type=float, default=24.0)
    parser.add_argument("--footprint-px", type=int, default=3)
    args = parser.parse_args()
    if args.mm_per_px <= 0 or args.sensor_spacing_mm <= 0:
        parser.error("scales and spacing must be positive")
    if args.footprint_px < 1 or args.footprint_px % 2 == 0:
        parser.error("footprint must be a positive odd integer")

    image = Image.open(args.image).convert("RGB")
    rgb = np.asarray(image)
    black = np.all(rgb == (0, 0, 0), axis=2)
    blue = np.all(rgb == (21, 112, 184), axis=2)
    traversable = black | blue
    distance = cv2.distanceTransform(traversable.astype(np.uint8), cv2.DIST_L2, 5)
    fixtures = json.loads(Path(args.fixtures_json).read_text())
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    all_results = {}
    overview = image.copy()
    overview_draw = ImageDraw.Draw(overview)

    for fixture_name, fixture in fixtures.items():
        start = nearest_traversable(traversable, fixture["start_px"])
        goal = nearest_traversable(traversable, fixture["checkpoint_px"])
        candidates = []
        lateral_offsets_px = (-4.0, -2.0, 0.0, 2.0, 4.0)
        for config in CONFIGS:
            route, path_cost = astar(
                traversable, distance, blue, start, goal,
                config['edge_weight'], config['blue_penalty'])
            smoothed = smooth_route(route)
            base_samples, path_length = resample_route(smoothed, spacing_px=1.0)
            for offset_px in lateral_offsets_px:
                offset_samples = []
                for i, (cx, cy) in enumerate(base_samples):
                    before = base_samples[max(0, i - 2)]
                    after = base_samples[min(len(base_samples) - 1, i + 2)]
                    dx, dy = after[0] - before[0], after[1] - before[1]
                    norm = max(1e-9, math.hypot(dx, dy))
                    nx, ny = dy / norm, -dx / norm
                    offset_samples.append((cx + nx * offset_px, cy + ny * offset_px))
                samples = np.asarray(offset_samples, dtype=float)
                sensor_rows, metrics = evaluate_candidate(
                    image, samples, args.footprint_px,
                    args.sensor_spacing_mm, args.mm_per_px)
                candidate = {
                    'config': config,
                    'lateral_offset_px': offset_px,
                    'lateral_offset_mm_provisional': round(offset_px * args.mm_per_px, 2),
                    'path_cost': round(path_cost, 3),
                    'path_length_px': round(path_length, 3),
                    'path_length_mm_provisional': round(path_length * args.mm_per_px, 2),
                    **metrics,
                }
                candidates.append((candidate, samples, sensor_rows))
        candidates.sort(
            key=lambda item: item[0]['sensor_observability_score_diagnostic_only'],
            reverse=True)
        best = candidates[0]
        all_results[fixture_name] = {
            'start_px': list(start),
            'goal_px': list(goal),
            'candidate_count': len(candidates),
            'candidates': [item[0] for item in candidates],
            'selected_by_sensor_score': {
                'route_config': best[0]['config']['name'],
                'lateral_offset_px': best[0]['lateral_offset_px'],
                'lateral_offset_mm_provisional': best[0]['lateral_offset_mm_provisional'],
            },
            'selection_note': 'diagnostic ranking only; not yet a deployable controller reference',
        }

        for candidate, samples, sensor_rows in candidates:
            csv_name = (
                fixture_name + '_' + candidate['config']['name'] + '_offset_'
                + ('%+.1f' % candidate['lateral_offset_px']) + 'px_oracle.csv'
            )
            csv_path = output / csv_name
            with csv_path.open('w', newline='') as csv_file:
                writer = csv.DictWriter(csv_file, fieldnames=list(sensor_rows[0].keys()))
                writer.writeheader()
                writer.writerows(sensor_rows)

        # Draw only the highest-scoring sensor-friendly candidate for each fixture.
        color = (0, 170, 0) if fixture_name.startswith('R_') else (0, 100, 220)
        points = [(int(round(x)), int(round(y))) for x, y in best[1]]
        if len(points) > 1:
            overview_draw.line(points, fill=color, width=3)
        draw = ImageDraw.Draw(overview)
        sx, sy = start
        gx, gy = goal
        draw.ellipse((sx-4, sy-4, sx+4, sy+4), outline=(255, 0, 0), width=2)
        draw.ellipse((gx-4, gy-4, gx+4, gy+4), outline=(0, 0, 0), width=2)

    summary = {
        "status": "god_view_raster_oracle_not_real_robot_control",
        "course_image_size_px": list(image.size),
        "mm_per_px_provisional": args.mm_per_px,
        "sensor_spacing_mm_provisional": args.sensor_spacing_mm,
        "sensor_footprint_px": args.footprint_px,
        "sensor_forward_mm": 35.0,\n        "kinematic_limits": {"wheel_track_mm": 144.0, "wheel_diameter_mm": 88.0, "nominal_straight_wheel_dps": 185.0, "max_wheel_dps": 225.0},
        "calibration": {
            "left_black_white": list(CALIBRATION["left"]),
            "right_black_white": list(CALIBRATION["right"]),
        },
        "route_cost_configurations": list(CONFIGS),
        "lateral_offsets_px_tested": [-4.0, -2.0, 0.0, 2.0, 4.0],
        "score_definition": (
            "80*robust_edge_fraction_pm1px + 0.35*median_gradient + "
            "0.60*p10_gradient + 0.40*median_threshold_margin + "
            "10*minimum_wheel_speed_ratio -30*BOTH_WHITE_fraction " +\n            "-25*BOTH_DARK_fraction -20*TRANSITION_fraction"
        ),
        "fixtures": all_results,
    }
    (output / "god_view_oracle_summary.json").write_text(json.dumps(summary, indent=2) + chr(10))
    overview.save(output / "god_view_oracle_overview.png")
    print("GOD_VIEW_ORACLE", json.dumps({
        name: {
            "selected": result["selected_by_sensor_score"],
            "candidates": result["candidates"],
        }
        for name, result in all_results.items()
    }, indent=2))


if __name__ == "__main__":
    main()
