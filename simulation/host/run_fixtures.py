"""Run original firmware on extracted competition course scenarios."""
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw


def main():
    exe, png, ppm, manifest, out = map(Path, sys.argv[1:])
    out.mkdir(parents=True, exist_ok=True)
    results = {}
    for name, config in json.loads(manifest.read_text()).items():
        sx, sy = config["start_px"]
        gx, gy = config["checkpoint_px"]
        radius = config["checkpoint_radius_px"]
        args = [
            str(exe.resolve()), "run", "plant", "long", str(ppm.resolve()),
            str(sx), str(sy), str(config["heading_image_deg"]),
            str(gx), str(gy), str(radius), str(config["max_duration_s"]),
        ]
        run = subprocess.run(args, capture_output=True, text=True, timeout=15)
        rows = [
            list(map(float, line.split(",")[1:]))
            for line in run.stdout.splitlines() if line.startswith("TRACE,")
        ]
        with (out / (name + ".csv")).open("w", newline="") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(["time_us", "x_mm", "y_mm", "heading_rad", "left_dps", "right_dps", "sensor_b_reflection", "sensor_d_reflection"])
            writer.writerows(rows)
        (out / (name + ".log")).write_text(run.stderr)

        points = [
            (sx + row[1] / 4.0, sy - row[2] / 4.0, row[0] / 1e6)
            for row in rows
        ]
        distances = [
            (math.hypot(x - gx, y - gy), x, y, time_s)
            for x, y, time_s in points
        ]
        closest = min(distances, default=(None, None, None, None))
        final = distances[-1] if distances else (None, None, None, None)

        image = Image.open(png).convert("RGB")
        draw = ImageDraw.Draw(image)
        if len(points) > 1:
            draw.line([(x, y) for x, y, _ in points], fill=(0, 180, 0), width=3)
        draw.ellipse((gx - 4, gy - 4, gx + 4, gy + 4), outline=(255, 100, 0), width=2)
        if closest[1] is not None:
            cx, cy = closest[1], closest[2]
            draw.ellipse((cx - 3, cy - 3, cx + 3, cy + 3), outline=(255, 0, 255), width=2)
            draw.line((cx, cy, gx, gy), fill=(255, 0, 255), width=1)
        if points:
            x, y, _ = points[-1]
            draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=(255, 0, 255))
        image.save(out / (name + "_overlay.png"))

        results[name] = {
            "exit_code": run.returncode,
            "checkpoint": "HOST CHECKPOINT 1" in run.stdout,
            "line_lost": "BOUNDARY recovery limit" in run.stderr,
            "samples": len(rows),
            "checkpoint_radius_px": radius,
            "closest_checkpoint_distance_px": None if closest[0] is None else round(closest[0], 2),
            "closest_checkpoint_point_px": None if closest[1] is None else [round(closest[1], 2), round(closest[2], 2)],
            "closest_checkpoint_time_s": None if closest[3] is None else round(closest[3], 3),
            "final_point_px": None if final[1] is None else [round(final[1], 2), round(final[2], 2)],
            "final_checkpoint_distance_px": None if final[0] is None else round(final[0], 2),
        }

    (out / "competition_metrics.json").write_text(json.dumps(results, indent=2) + chr(10))
    print(json.dumps(results, indent=2))
    if any(value["exit_code"] != 0 or not value["samples"] for value in results.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
