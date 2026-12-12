"""Compare provisional lateral sensor geometry configurations.

The sweep is a raster-model sensitivity study, not a measurement of the physical
SPIKE color sensors. Geometry values must be calibrated against hardware later.
"""
import argparse
import csv
import json
from pathlib import Path

from PIL import Image

from sensor_sweep import CALIBRATION, firmware_reflection, sample_rgb


def intervals(values):
    if not values:
        return []
    values = sorted(values)
    groups = []
    start = previous = values[0]
    for value in values[1:]:
        if value != previous + 1:
            groups.append([start, previous])
            start = value
        previous = value
    groups.append([start, previous])
    return groups


def classify(left, right):
    left_dark, right_dark = left <= 45.0, right <= 45.0
    left_white, right_white = left >= 70.0, right >= 70.0
    if left_white and right_white:
        return "BOTH_WHITE"
    if left_dark and right_dark:
        return "BOTH_DARK"
    if left_dark and right_white:
        return "LEFT_DARK_RIGHT_WHITE"
    if right_dark and left_white:
        return "LEFT_WHITE_RIGHT_DARK"
    return "TRANSITION"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("output_dir")
    parser.add_argument("--center-x-px", type=float, default=570.0)
    parser.add_argument("--sample-y-px", type=float, default=200.0)
    parser.add_argument("--mm-per-px", type=float, default=4.0)
    parser.add_argument("--offset-min-mm", type=int, default=-48)
    parser.add_argument("--offset-max-mm", type=int, default=48)
    args = parser.parse_args()

    if args.mm_per_px <= 0 or args.offset_min_mm > args.offset_max_mm:
        parser.error("invalid pixel scale or offset range")

    image = Image.open(args.image).convert("RGB")
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    detail_path = output_dir / "sensor_geometry_sweep.csv"
    summary_path = output_dir / "sensor_geometry_summary.json"
    spacings = [16, 20, 24, 28, 32]
    footprints = [1, 3, 5]
    summary = []

    with detail_path.open("w", newline="") as detail_file:
        writer = csv.writer(detail_file)
        writer.writerow([
            "sensor_spacing_mm", "footprint_px", "offset_mm",
            "left_reflection", "right_reflection", "left_norm", "right_norm",
            "difference", "sum", "state",
        ])
        for spacing in spacings:
            for footprint in footprints:
                states = {}
                for offset in range(args.offset_min_mm, args.offset_max_mm + 1):
                    half = spacing / 2.0
                    left_x = args.center_x_px + (offset + half) / args.mm_per_px
                    right_x = args.center_x_px + (offset - half) / args.mm_per_px
                    left_channels, left_count = sample_rgb(
                        image, left_x, args.sample_y_px, footprint)
                    right_channels, right_count = sample_rgb(
                        image, right_x, args.sample_y_px, footprint)
                    _, left_raw, left = firmware_reflection(
                        left_channels, left_count, CALIBRATION["left"])
                    _, right_raw, right = firmware_reflection(
                        right_channels, right_count, CALIBRATION["right"])
                    state = classify(left, right)
                    states[offset] = state
                    writer.writerow([
                        spacing, footprint, offset, left_raw, right_raw,
                        round(left, 4), round(right, 4),
                        round(left - right, 4), round(left + right, 4), state,
                    ])

                buckets = {
                    name: [offset for offset, state in states.items() if state == name]
                    for name in (
                        "BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
                        "LEFT_WHITE_RIGHT_DARK", "TRANSITION",
                    )
                }
                visible = [
                    offset for offset in states
                    if states[offset] != "BOTH_WHITE"
                ]
                edge = (
                    buckets["LEFT_DARK_RIGHT_WHITE"]
                    + buckets["LEFT_WHITE_RIGHT_DARK"]
                )
                item = {
                    "sensor_spacing_mm": spacing,
                    "footprint_px": footprint,
                    "normal_tracking_visible_offset_intervals_mm": intervals(visible),
                    "one_dark_one_white_edge_intervals_mm": intervals(edge),
                    "both_white_offset_intervals_mm": intervals(buckets["BOTH_WHITE"]),
                    "both_dark_offset_intervals_mm": intervals(buckets["BOTH_DARK"]),
                    "transition_offset_intervals_mm": intervals(buckets["TRANSITION"]),
                    "counts": {key: len(value) for key, value in buckets.items()},
                    "interpretation": (
                        "provisional raster model; thresholds are firmware thresholds; "
                        "not physical sensor validation"
                    ),
                }
                summary.append(item)
                print(
                    "GEOMETRY",
                    f"spacing={spacing}mm",
                    f"footprint={footprint}px",
                    f"visible={len(visible)}",
                    f"edge={len(edge)}",
                    f"both_white={len(buckets['BOTH_WHITE'])}",
                    f"both_dark={len(buckets['BOTH_DARK'])}",
                    f"transition={len(buckets['TRANSITION'])}",
                )

    metadata = {
        "image": args.image,
        "center_x_px": args.center_x_px,
        "sample_y_px": args.sample_y_px,
        "mm_per_px": args.mm_per_px,
        "offset_range_mm": [args.offset_min_mm, args.offset_max_mm],
        "sensor_spacing_values_mm": spacings,
        "footprint_values_px": footprints,
        "classification_thresholds": {"dark_max": 45.0, "white_min": 70.0},
        "calibration": {
            "left_black_white": list(CALIBRATION["left"]),
            "right_black_white": list(CALIBRATION["right"]),
        },
        "status": "provisional_simulation_geometry_not_hardware_measurement",
        "results": summary,
    }
    summary_path.write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"GEOMETRY_SUMMARY {summary_path}")
    print(f"GEOMETRY_DETAIL {detail_path}")


if __name__ == "__main__":
    main()
