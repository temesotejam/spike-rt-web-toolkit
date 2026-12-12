"""Validate fixture start/checkpoint coordinates against the reconstructed course raster."""
import json
import math
import sys
from pathlib import Path
from PIL import Image

COLORS = {
    "BLACK": (0, 0, 0),
    "BLUE": (21, 112, 184),
    "RED": (217, 56, 53),
}


def nearest(image, x, y, color, radius=30):
    px, py = round(x), round(y)
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            sx, sy = px + dx, py + dy
            if 0 <= sx < image.width and 0 <= sy < image.height:
                if image.getpixel((sx, sy)) == color:
                    distance = math.hypot(dx, dy)
                    if best is None or distance < best[0]:
                        best = (distance, sx, sy)
    if best is None:
        return {"distance_px": None, "pixel": None}
    return {"distance_px": round(best[0], 2), "pixel": [best[1], best[2]]}


def inspect(image, point):
    return {name: nearest(image, point[0], point[1], color)
            for name, color in COLORS.items()}


def main():
    image = Image.open(sys.argv[1]).convert("RGB")
    manifest = json.loads(Path(sys.argv[2]).read_text())
    result = {}
    for name, fixture in manifest.items():
        sx, sy = fixture["start_px"]
        gx, gy = fixture["checkpoint_px"]
        heading = math.radians(fixture["heading_image_deg"])
        forward = 35.0 / 4.0
        half_spacing = 12.0 / 4.0
        fx, fy = math.cos(heading), math.sin(heading)
        # B is the left sensor in the host adapter's body-frame convention.
        nx, ny = math.sin(heading), -math.cos(heading)
        # host_spike.c offsets the robot reference point by +half-spacing
        # along the B-side normal before the sensors are sampled.
        sensor_row = (
            sx + fx * forward + nx * half_spacing,
            sy + fy * forward + ny * half_spacing,
        )
        left_sensor = (
            sensor_row[0] + nx * half_spacing,
            sensor_row[1] + ny * half_spacing,
        )
        right_sensor = (
            sensor_row[0] - nx * half_spacing,
            sensor_row[1] - ny * half_spacing,
        )
        result[name] = {
            "start_px": [sx, sy],
            "heading_image_deg": fixture["heading_image_deg"],
            "start_robot_center_nearest": inspect(image, (sx, sy)),
            "start_sensor_row_px": [round(sensor_row[0], 2), round(sensor_row[1], 2)],
            "sensor_geometry_note": (
                "matches host_spike.c initial chassis offset and 35 mm sensor-forward placement"
            ),
            "left_sensor_nearest": inspect(image, left_sensor),
            "right_sensor_nearest": inspect(image, right_sensor),
            "checkpoint_px": [gx, gy],
            "checkpoint_nearest": inspect(image, (gx, gy)),
            "checkpoint_radius_px": fixture["checkpoint_radius_px"],
            "max_duration_s": fixture["max_duration_s"],
        }
    output = Path(sys.argv[3])
    output.write_text(json.dumps(result, indent=2) + chr(10))
    print("FIXTURE GEOMETRY VALIDATION", json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
