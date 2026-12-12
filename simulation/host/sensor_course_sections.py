"""Sample sensor responses across representative 2D course sections.

Section centers are derived from the current fixture start/checkpoint pairs.
The straight-line chord is a provisional local tangent, especially on curves.
This is a raster sensitivity experiment, not physical sensor validation.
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("fixtures_json")
    parser.add_argument("output_dir")
    parser.add_argument("--mm-per-px", type=float, default=4.0)
    parser.add_argument("--offset-min-mm", type=int, default=-48)
    parser.add_argument("--offset-max-mm", type=int, default=48)
    args = parser.parse_args()
    if args.mm_per_px <= 0 or args.offset_min_mm > args.offset_max_mm:
        parser.error("invalid scale or offset range")

    image = Image.open(args.image).convert("RGB")
    fixtures = json.loads(Path(args.fixtures_json).read_text())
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
            "section", "center_x_px", "center_y_px", "heading_image_deg",
            "spacing_mm", "footprint_px", "offset_mm",
            "left_norm", "right_norm", "difference", "sum", "state",
        ])
        for name, fixture in fixtures.items():
            sx, sy = fixture["start_px"]
            gx, gy = fixture["checkpoint_px"]
            cx, cy = (sx + gx) / 2.0, (sy + gy) / 2.0
            dx, dy = gx - sx, gy - sy
            if math.hypot(dx, dy) < 1:
                raise ValueError(f"degenerate fixture chord: {name}")
            theta = math.atan2(dy, dx)
            # Positive lateral direction is the left sensor side. This sign
            # convention matches the existing straight-section sweep.
            nx, ny = math.sin(theta), -math.cos(theta)
            for spacing in spacings:
                half_px = spacing / (2.0 * args.mm_per_px)
                for footprint in footprints:
                    state_by_offset = {}
                    for offset in range(args.offset_min_mm, args.offset_max_mm + 1):
                        lateral_px = offset / args.mm_per_px
                        left_x = cx + nx * (lateral_px + half_px)
                        left_y = cy + ny * (lateral_px + half_px)
                        right_x = cx + nx * (lateral_px - half_px)
                        right_y = cy + ny * (lateral_px - half_px)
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
                            name, round(cx, 2), round(cy, 2),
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
                    summaries.append({
                        "section": name,
                        "center_px": [round(cx, 2), round(cy, 2)],
                        "chord_heading_image_deg": round(math.degrees(theta), 2),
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
        "mm_per_px": args.mm_per_px,
        "offset_range_mm": [args.offset_min_mm, args.offset_max_mm],
        "spacings_mm": list(spacings),
        "footprints_px": list(footprints),
        "classification_thresholds": {"dark_max": 45, "white_min": 70},
        "status": "provisional_2d_raster_sections_chord_tangent_not_hardware_measurement",
        "results": summaries,
    }
    summary_path.write_text(json.dumps(metadata, indent=2) + "\n")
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
