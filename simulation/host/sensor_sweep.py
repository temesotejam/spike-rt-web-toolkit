"""Sweep the host raster through the same RGB_I/calibration pipeline as firmware.

Geometry remains provisional: 4 mm/px, 24 mm sensor-center spacing, and the
sample row/center below are simulation assumptions, not measured hardware data.
"""
import csv
import math
import sys
from PIL import Image

IMAGE_PATH = sys.argv[1]
CSV_PATH = sys.argv[2]
CENTER_X = 570.0
SAMPLE_Y = 200.0
MM_PER_PIXEL = 4.0
SENSOR_HALF_SPACING_MM = 12.0
CALIBRATION = {
    "left": (26.4, 82.4),   # SPIKE port B: black, white
    "right": (21.1, 72.1),  # SPIKE port D: black, white
}


def round_half_up(value):
    """Match C lround() for the non-negative sensor values used here."""
    return math.floor(value + 0.5)


def sample_rgb(image, x, y):
    px = math.floor(x + 0.5)
    py = math.floor(y + 0.5)
    channels = [0, 0, 0]
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            rgb = image.getpixel((px + dx, py + dy))
            for channel in range(3):
                channels[channel] += rgb[channel]
    return channels


def firmware_reflection(channels, calibration):
    """Mirror host_spike.c RGB_I generation and firmware read_color_sample()."""
    black, white = calibration
    rgb_i = [
        round_half_up((black + (white - black) * total / 2295.0) * 10.24)
        for total in channels
    ]
    reflection = sum(rgb_i) * 100 // 3072
    normalized = max(0.0, min(100.0,
        (reflection - black) * 100.0 / (white - black)))
    return rgb_i, reflection, normalized


def main():
    image = Image.open(IMAGE_PATH).convert("RGB")
    with open(CSV_PATH, "w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow([
            "offset_mm",
            "left_rgb_r", "left_rgb_g", "left_rgb_b", "left_reflection",
            "right_rgb_r", "right_rgb_g", "right_rgb_b", "right_reflection",
            "left_norm", "right_norm", "difference", "sum",
        ])
        for offset in range(-48, 49):
            left_channels = sample_rgb(
                image, CENTER_X + (offset + SENSOR_HALF_SPACING_MM) / MM_PER_PIXEL,
                SAMPLE_Y)
            right_channels = sample_rgb(
                image, CENTER_X + (offset - SENSOR_HALF_SPACING_MM) / MM_PER_PIXEL,
                SAMPLE_Y)
            left_rgb, left_raw, left = firmware_reflection(
                left_channels, CALIBRATION["left"])
            right_rgb, right_raw, right = firmware_reflection(
                right_channels, CALIBRATION["right"])
            difference = left - right
            total = left + right
            writer.writerow([
                offset, *left_rgb, left_raw, *right_rgb, right_raw,
                left, right, difference, total,
            ])
            if offset % 4 == 0:
                print("SENSOR_SWEEP", offset, round(left, 1),
                      round(right, 1), round(difference, 1))


if __name__ == "__main__":
    main()
