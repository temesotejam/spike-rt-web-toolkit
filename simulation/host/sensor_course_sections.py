"""Analyze sensor response across 2D course sections along simulated trajectories.

Uses the 24 mm baseline fixture trajectories as local path references. This
avoids using a straight start-to-checkpoint chord on curved fixtures. It remains
a provisional raster/host-model study, not physical sensor validation.
"""
import argparse
import csv
import json
import math
from pathlib import Path

from PIL import Image

from sensor_sweep import CALIBRATION, firmware_reflection, sample_rgb


def state(left, right):
    if left >= 70 and right >= 70:
        return "BOTH_WHITE"
    if left <= 45 and right <= 45:
        return "BOTH_DARK"
    if left <= 45 and right >= 70:
        return "LEFT_DARK_RIGHT_WHITE"
    if right <= 45 and left >= 70:
        return "LEFT_WHITE_RIGHT_DARK"
    return "TRANSITION"


def cross_section_profile(image, x, y, nx, ny, half_width_px=20.0, step_px=0.5):
    samples = []
    count = int(round(2.0 * half_width_px / step_px)) + 1
    for index in range(count):
        offset = -half_width_px + index * step_px
        px = math.floor(x + nx * offset + 0.5)
        py = math.floor(y + ny * offset + 0.5)
        if 0 <= px < image.width and 0 <= py < image.height:
            rgb = image.getpixel((px, py))
            label = 'BLACK' if rgb == (0, 0, 0) else 'BLUE' if rgb == (21, 112, 184) else 'RED' if rgb == (217, 56, 53) else 'WHITE'
        else:
            label = 'OUTSIDE'
        samples.append((round(offset, 2), label))
    runs = []
    start = 0
    while start < len(samples):
        label = samples[start][1]
        end = start
        while end + 1 < len(samples) and samples[end + 1][1] == label:
            end += 1
        if label != 'WHITE':
            runs.append({
                'color': label,
                'start_offset_px': samples[start][0],
                'end_offset_px': samples[end][0],
                'width_px': round(samples[end][0] - samples[start][0] + step_px, 2),
            })
        start = end + 1
    black_runs = [run for run in runs if run['color'] == 'BLACK']
    nearest = min(black_runs, key=lambda run: abs((run['start_offset_px'] + run['end_offset_px']) / 2.0)) if black_runs else None
    return {
        'nonwhite_runs': runs,
        'black_run_count': len(black_runs),
        'nearest_black_run_width_px': None if nearest is None else nearest['width_px'],
        'nearest_black_run_center_offset_px': None if nearest is None else round((nearest['start_offset_px'] + nearest['end_offset_px']) / 2.0, 2),
    }

def nearest_black_distance(image, x, y, radius_px=20):
    px, py = math.floor(x + 0.5), math.floor(y + 0.5)
    best = None
    for dy in range(-radius_px, radius_px + 1):
        for dx in range(-radius_px, radius_px + 1):
            sx, sy = px + dx, py + dy
            if 0 <= sx < image.width and 0 <= sy < image.height:
                if image.getpixel((sx, sy)) == (0, 0, 0):
                    distance = math.hypot(dx, dy)
                    if best is None or distance < best:
                        best = distance
    return None if best is None else round(best, 2)

def intervals(values):
    values = sorted(values)
    if not values:
        return []
    result = []
    start = previous = values[0]
    for value in values[1:]:
        if value != previous + 1:
            result.append([start, previous])
            start = value
        previous = value
    result.append([start, previous])
    return result


def load_trajectory(path, start_px):
    rows = []
    with path.open(newline="") as source:
        for row in csv.DictReader(source):
            rows.append({
                "x": start_px[0] + float(row["x_mm"]) / 4.0,
                "y": start_px[1] - float(row["y_mm"]) / 4.0,
            })
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("fixtures_json")
    parser.add_argument("trajectory_dir")
    parser.add_argument("output_dir")
    parser.add_argument("--mm-per-px", type=float, default=4.0)
    parser.add_argument("--sensor-forward-mm", type=float, default=35.0)
    parser.add_argument("--offset-min-mm", type=int, default=-48)
    parser.add_argument("--offset-max-mm", type=int, default=48)
    args = parser.parse_args()
    if args.mm_per_px <= 0 or args.offset_min_mm > args.offset_max_mm:
        parser.error("invalid scale or offset range")

    image = Image.open(args.image).convert("RGB")
    fixtures = json.loads(Path(args.fixtures_json).read_text())
    trajectory_dir = Path(args.trajectory_dir)
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    detail_path = output / "sensor_course_sections.csv"
    summary_path = output / "sensor_course_sections.json"
    spacings = (20, 24)
    footprints = (1, 3, 5)
    summaries = []

    with detail_path.open("w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "section", "trajectory_fraction", "center_x_px", "center_y_px",
            "heading_image_deg", "spacing_mm", "footprint_px", "offset_mm",
            "left_norm", "right_norm", "difference", "sum", "state",
        ])
        for name, fixture in fixtures.items():
            trajectory = load_trajectory(
                trajectory_dir / (name + ".csv"), fixture["start_px"])
            if len(trajectory) < 5:
                raise ValueError(f"trajectory too short for local tangent: {name}")
            # Three positions along the simulated path; local tangents are
            # computed from nearby trajectory samples, not start-goal chords.
            fractions = (0.25, 0.50, 0.75)
            for fraction in fractions:
                index = max(2, min(len(trajectory) - 3,
                    round(fraction * (len(trajectory) - 1))))
                center = trajectory[index]
                before, after = trajectory[index - 2], trajectory[index + 2]
                dx, dy = after["x"] - before["x"], after["y"] - before["y"]
                if math.hypot(dx, dy) < 1e-6:
                    raise ValueError(f"zero local tangent: {name} at {fraction}")
                theta = math.atan2(dy, dx)
                # Image-coordinate normal. Positive offset corresponds to
                # the left B sensor side for the existing straight fixture.
                nx, ny = math.sin(theta), -math.cos(theta)
                fx, fy = math.cos(theta), math.sin(theta)
                sensor_row_x = center['x'] + fx * args.sensor_forward_mm / args.mm_per_px
                sensor_row_y = center['y'] + fy * args.sensor_forward_mm / args.mm_per_px
                section_name = f'{name}_p{int(fraction * 100):02d}'

                for spacing in spacings:
                    half_px = spacing / (2.0 * args.mm_per_px)
                    for footprint in footprints:
                        state_by_offset = {}
                        for offset in range(args.offset_min_mm, args.offset_max_mm + 1):
                            lateral_px = offset / args.mm_per_px
                            left_x = sensor_row_x + nx * (lateral_px + half_px)
                            left_y = sensor_row_y + ny * (lateral_px + half_px)
                            right_x = sensor_row_x + nx * (lateral_px - half_px)
                            right_y = sensor_row_y + ny * (lateral_px - half_px)
                            left_channels, left_count = sample_rgb(
                                image, left_x, left_y, footprint)
                            right_channels, right_count = sample_rgb(
                                image, right_x, right_y, footprint)
                            _, _, left = firmware_reflection(
                                left_channels, left_count, CALIBRATION["left"])
                            _, _, right = firmware_reflection(
                                right_channels, right_count, CALIBRATION["right"])
                            label = state(left, right)
                            state_by_offset[offset] = label
                            writer.writerow([
                                section_name, fraction,
                                round(center["x"], 2), round(center["y"], 2),
                                round(math.degrees(theta), 2), spacing, footprint,
                                offset, round(left, 4), round(right, 4),
                                round(left - right, 4), round(left + right, 4), label,
                            ])
                        groups = {
                            label: [offset for offset, actual in state_by_offset.items()
                                    if actual == label]
                            for label in (
                                "BOTH_WHITE", "BOTH_DARK",
                                "LEFT_DARK_RIGHT_WHITE", "LEFT_WHITE_RIGHT_DARK",
                                "TRANSITION",
                            )
                        }
                        visible = [offset for offset, label in state_by_offset.items()
                                   if label != "BOTH_WHITE"]
                        center_black_distance = nearest_black_distance(
                            image, center["x"], center["y"])
                        center_black_distance = nearest_black_distance(image, center['x'], center['y'])
                        left_black_distance = nearest_black_distance(
                            image, sensor_row_x + nx * half_px, sensor_row_y + ny * half_px)
                        right_black_distance = nearest_black_distance(
                            image, sensor_row_x - nx * half_px, sensor_row_y - ny * half_px)
                        line_profile = cross_section_profile(
                            image, sensor_row_x, sensor_row_y, nx, ny)
                            image, sensor_row_x, sensor_row_y, nx, ny)
                        summaries.append({
                            "section": section_name,
                            "trajectory_fraction": fraction,
                            "center_px": [round(center["x"], 2), round(center["y"], 2)],
                            "sensor_row_px": [round(sensor_row_x, 2), round(sensor_row_y, 2)],
                            "sensor_forward_mm": args.sensor_forward_mm,
                            "local_heading_image_deg": round(math.degrees(theta), 2),
                            "center_nearest_black_px": center_black_distance,
                            "left_sensor_nearest_black_px": left_black_distance,
                            "right_sensor_nearest_black_px": right_black_distance,
                            "cross_section_profile": line_profile,
                            "spacing_mm": spacing,
                            "footprint_px": footprint,
                            "visible_intervals_mm": intervals(visible),
                            "both_white_intervals_mm": intervals(groups["BOTH_WHITE"]),
                            "both_dark_intervals_mm": intervals(groups["BOTH_DARK"]),
                            "left_dark_right_white_intervals_mm": intervals(
                                groups["LEFT_DARK_RIGHT_WHITE"]),
                            "left_white_right_dark_intervals_mm": intervals(
                                groups["LEFT_WHITE_RIGHT_DARK"]),
                            "transition_intervals_mm": intervals(groups["TRANSITION"]),
                            "counts": {key: len(value) for key, value in groups.items()},
                        })

    metadata = {
        "image": args.image,
        "fixtures_json": args.fixtures_json,
        "trajectory_dir": args.trajectory_dir,
        "mm_per_px": args.mm_per_px,
        "sensor_forward_mm": args.sensor_forward_mm,
        "offset_range_mm": [args.offset_min_mm, args.offset_max_mm],
        "spacings_mm": list(spacings),
        "footprints_px": list(footprints),
        "classification_thresholds": {"dark_max": 45, "white_min": 70},
        "status": "provisional_raster_sections_along_24mm_host_trajectories_not_hardware_measurement",
        "results": summaries,
    }
    summary_path.write_text(json.dumps(metadata, indent=2) + chr(10))
    print(f"COURSE_SECTION_SUMMARY {summary_path}")
    print(f"COURSE_SECTION_DETAIL {detail_path}")
    for item in summaries:
        print("COURSE_SECTION", item["section"],
              f"spacing={item['spacing_mm']}",
              f"footprint={item['footprint_px']}",
              f"both_white={item['counts']['BOTH_WHITE']}",
              f"both_dark={item['counts']['BOTH_DARK']}",
              f"transition={item['counts']['TRANSITION']}")


if __name__ == "__main__":
    main()
