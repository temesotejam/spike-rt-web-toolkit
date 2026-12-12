"""Sweep lateral sensor response through the firmware RGB_I pipeline.

All image-to-mm geometry is explicitly configurable and provisional. The
defaults reproduce the current host scenario; they are not hardware measurements.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from PIL import Image

CALIBRATION = {
    "left": (26.4, 82.4),   # SPIKE port B: black, white
    "right": (21.1, 72.1),  # SPIKE port D: black, white
}


def sample_rgb(image, x, y, footprint_px):
    px = math.floor(x + 0.5)
    py = math.floor(y + 0.5)
    radius = footprint_px // 2
    channels = [0, 0, 0]
    count = 0
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            rgb = image.getpixel((px + dx, py + dy))
            for channel in range(3):
                channels[channel] += rgb[channel]
            count += 1
    return channels, count


def firmware_reflection(channels, count, calibration):
    black, white = calibration
    channel_max = 255.0 * count
    rgb_i = [
        math.floor((black + (white - black) * total / channel_max) * 10.24 + 0.5)
        for total in channels
    ]
    reflection = sum(rgb_i) * 100 // 3072
    normalized = max(0.0, min(100.0,
        (reflection - black) * 100.0 / (white - black)))
    return rgb_i, reflection, normalized


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("csv")
    parser.add_argument("--center-x-px", type=float, default=570.0)
    parser.add_argument("--sample-y-px", type=float, default=200.0)
    parser.add_argument("--mm-per-px", type=float, default=4.0)
    parser.add_argument("--sensor-spacing-mm", type=float, default=24.0)
    parser.add_argument("--footprint-px", type=int, default=3)
    parser.add_argument("--offset-min-mm", type=int, default=-48)
    parser.add_argument("--offset-max-mm", type=int, default=48)
    args = parser.parse_args()

    if args.mm_per_px <= 0 or args.sensor_spacing_mm < 0:
        parser.error("mm-per-px must be positive and sensor-spacing-mm non-negative")
    if args.footprint_px < 1 or args.footprint_px % 2 == 0:
        parser.error("footprint-px must be a positive odd integer")
    if args.offset_min_mm > args.offset_max_mm:
        parser.error("offset-min-mm must not exceed offset-max-mm")

    image = Image.open(args.image).convert("RGB")
    half_spacing = args.sensor_spacing_mm / 2.0
    csv_path = Path(args.csv)
    metadata_path = csv_path.with_suffix(".json")
    metadata = {
        "image": str(args.image),
        "center_x_px": args.center_x_px,
        "sample_y_px": args.sample_y_px,
        "mm_per_px": args.mm_per_px,
        "sensor_spacing_mm": args.sensor_spacing_mm,
        "footprint_px": args.footprint_px,
        "offset_min_mm": args.offset_min_mm,
        "offset_max_mm": args.offset_max_mm,
        "calibration": {
            "left_black_white": list(CALIBRATION["left"]),
            "right_black_white": list(CALIBRATION["right"]),
        },
        "status": "provisional_simulation_geometry_not_hardware_measurement",
    }
    with csv_path.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow([
            "offset_mm",
            "left_rgb_r", "left_rgb_g", "left_rgb_b", "left_reflection",
            "right_rgb_r", "right_rgb_g", "right_rgb_b", "right_reflection",
            "left_norm", "right_norm", "difference", "sum",
        ])
        for offset in range(args.offset_min_mm, args.offset_max_mm + 1):
            left_x = args.center_x_px + (offset + half_spacing) / args.mm_per_px
            right_x = args.center_x_px + (offset - half_spacing) / args.mm_per_px
            left_channels, left_count = sample_rgb(
                image, left_x, args.sample_y_px, args.footprint_px)
            right_channels, right_count = sample_rgb(
                image, right_x, args.sample_y_px, args.footprint_px)
            left_rgb, left_raw, left = firmware_reflection(
                left_channels, left_count, CALIBRATION["left"])
            right_rgb, right_raw, right = firmware_reflection(
                right_channels, right_count, CALIBRATION["right"])
            difference = left - right
            total = left + right
            writer.writerow([
                offset, *left_rgb, left_raw, *right_rgb, right_raw,
                left, right, difference, total,
            ])
            if offset % 4 == 0:
                print("SENSOR_SWEEP", offset, round(left, 1),
                      round(right, 1), round(difference, 1))

    metadata_path.write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"SENSOR_SWEEP_METADATA {metadata_path}")


if __name__ == "__main__":
    main()
