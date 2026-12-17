"""Run the real firmware host plant over each complete ordered 1->9 route.

The course route is fixed by the approved waypoint order. The executable is
compiled from the unchanged firmware source; this script only sets host test
inputs and records chassis/sensor traces.
"""
import csv
import json
import math
import os
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw
import cv2
import numpy as np


SENSOR_FORWARD_MM = 35.0
MM_PER_PX = 4.0


def load_route(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def reference_chassis_path(sensor_rows):
    points = []
    for row in sensor_rows:
        x, y = float(row["x_px"]), float(row["y_px"])
        heading = math.radians(float(row["heading_image_deg"]))
        points.append((
            x - math.cos(heading) * SENSOR_FORWARD_MM / MM_PER_PX,
            y - math.sin(heading) * SENSOR_FORWARD_MM / MM_PER_PX,
        ))
    return points


def nearest_path_index(point, path):
    x, y = point
    return min(
        range(len(path)),
        key=lambda i: (path[i][0]-x)**2 + (path[i][1]-y)**2,
    )


def main():
    exe, ppm, image_path, waypoint_path, route_dir, output_dir = map(Path, sys.argv[1:])
    waypoints = json.loads(waypoint_path.read_text())
    output_dir.mkdir(parents=True, exist_ok=True)
    summary = {}
    overview = Image.open(image_path).convert("RGB")
    course_rgb = np.asarray(overview)
    track_mask = np.all(course_rgb == (0, 0, 0), axis=2) | np.all(
        course_rgb == (21, 112, 184), axis=2)
    # Distance from each pixel to the actual black/blue course marking.
    # Unlike nearest-route-point error, this remains meaningful at overlaps.
    line_distance_px = cv2.distanceTransform(
        (~track_mask).astype(np.uint8), cv2.DIST_L2, 5)
    draw = ImageDraw.Draw(overview)

    # Host-only perturbations; keep reference waypoints and goal unchanged.
    only_route = os.environ.get("HOST_TEST_ROUTE")
    if only_route and only_route not in waypoints["routes"]:
        raise ValueError(f"Unknown HOST_TEST_ROUTE: {only_route}")
    # Legacy is the historical common host origin. Course mode starts R
    # with B on black and D on white for the provisional 20 mm raster.
    # Explicit legacy lateral offsets remain absolute to reproduce old runs.
    placement = os.environ.get("HOST_START_PLACEMENT", "legacy")
    if placement not in ("legacy", "course"):
        raise ValueError("HOST_START_PLACEMENT must be legacy or course")
    if placement == "course" and "HOST_START_LATERAL_MM" in os.environ:
        raise ValueError("Use HOST_START_ERROR_MM for perturbations in course placement")
    lateral_error_mm = float(os.environ.get("HOST_START_ERROR_MM", "0"))
    lateral_override = float(os.environ.get("HOST_START_LATERAL_MM", "0"))
    heading_delta = float(os.environ.get("HOST_START_HEADING_DEG", "0"))
    forward_mm = float(os.environ.get("HOST_START_FORWARD_MM", "0"))
    if not all(math.isfinite(v) for v in (lateral_error_mm, lateral_override, heading_delta, forward_mm)):
        raise ValueError("Non-finite host start perturbation")
    for route_name, items in waypoints["routes"].items():
        if only_route and route_name != only_route:
            continue
        start, goal = items[0], items[-1]
        nominal_lateral = 28.0 if placement == "course" and route_name == "right_route" else lateral_override
        lateral_mm = nominal_lateral + lateral_error_mm
        sx, sy = start["point_px"]
        gx, gy = goal["point_px"]
        heading = float(start.get("heading_image_deg", 90.0))
        base_heading = math.radians(heading)
        sx += (-math.sin(base_heading) * lateral_mm + math.cos(base_heading) * forward_mm) / MM_PER_PX
        sy += (math.cos(base_heading) * lateral_mm + math.sin(base_heading) * forward_mm) / MM_PER_PX
        heading += heading_delta
        radius = float(goal.get("goal_radius_px", 12.0))
        max_duration = float(goal.get("max_duration_s", 100.0))
        args = [
            str(exe.resolve()), "run", "plant", "long", str(ppm.resolve()),
            str(sx), str(sy), str(heading),
            str(gx), str(gy), str(radius), str(max_duration),
        ]
        env = os.environ.copy()
        env.pop("HOST_FAST_SIM", None)
        env.setdefault("HOST_SENSOR_CENTER_SPACING_MM", "24")
        env.setdefault("HOST_SENSOR_FOOTPRINT_PX", "3")
        env["HOST_BOUNDARY_MODE"] = "RIGHT" if route_name == "right_route" else "LEFT"
        run = subprocess.run(
            args, capture_output=True, text=True, timeout=360, env=env)

        traces = []
        for line in run.stdout.splitlines():
            if line.startswith("TRACE,"):
                values = list(map(float, line.split(",")[1:]))
                if len(values) == 14:
                    traces.append(values)
        trace_path = output_dir / f"{route_name}_firmware_trace.csv"
        with trace_path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time_us", "x_mm", "y_mm", "heading_rad",
                "left_dps", "right_dps", "sensor_b_reflection",
                "sensor_d_reflection", "sensor_b_r", "sensor_b_g", "sensor_b_b",
                "sensor_d_r", "sensor_d_g", "sensor_d_b",
            ])
            writer.writerows(traces)
        (output_dir / f"{route_name}_firmware.log").write_text(run.stderr)

        reference_rows = load_route(route_dir / f"{route_name}_ordered_route.csv")
        reference = reference_chassis_path(reference_rows)
        actual = [
            (sx + row[1] / MM_PER_PX, sy - row[2] / MM_PER_PX)
            for row in traces
        ]
        # Host trace clock is absolute; route event clock is relative to RUN.
        # Record exact absolute timestamps in firmware before mapping events.
        import re
        event_positions = []
        event_image = Image.open(image_path).convert("RGB")
        ed = ImageDraw.Draw(event_image)
        if len(actual) > 1:
            ed.line(actual, fill=(0,190,210), width=3)
        pending = None
        for line in run.stderr.splitlines():
            m = re.search(r'ROUTE event_absolute_us=(\d+)', line)
            if m:
                pending = int(m.group(1))
            m = re.search(r'ROUTE event=(\d+)', line)
            if m and pending is not None and traces:
                idx = min(range(len(traces)), key=lambda i: abs(traces[i][0]-pending))
                x,y = actual[idx]
                event_positions.append(dict(event=int(m.group(1)), time_us=pending,
                    x_px=x,y_px=y, trace_delta_us=traces[idx][0]-pending))
                ed.ellipse((x-7,y-7,x+7,y+7),fill=(255,220,0),outline=(0,0,0))
                ed.text((x+9,y-10),m.group(1),fill=(180,0,0),stroke_width=1,stroke_fill=(255,255,255))
                pending = None
        event_image.save(output_dir / f"{route_name}_event_positions.png")
        (output_dir / f"{route_name}_event_positions.json").write_text(json.dumps(event_positions,indent=2))
        errors = []
        progresses = []
        line_distances = []
        for point in actual:
            px = min(max(int(round(point[0])), 0), line_distance_px.shape[1]-1)
            py = min(max(int(round(point[1])), 0), line_distance_px.shape[0]-1)
            line_distances.append(float(line_distance_px[py, px]))
        # Forward-only local matching prevents a nearest-point jump to a
        # nearby later branch where the course overlaps.
        route_cursor = 0
        for point in actual:
            search_end = min(len(reference), route_cursor + 101)
            index = min(
                range(route_cursor, max(route_cursor + 1, search_end)),
                key=lambda i: (reference[i][0]-point[0])**2 +
                              (reference[i][1]-point[1])**2,
            )
            route_cursor = max(route_cursor, index)
            progresses.append(index / max(1, len(reference)-1))
            errors.append(math.hypot(
                point[0]-reference[index][0], point[1]-reference[index][1]))

        # Goal proximity alone cannot prove traversal of the required loops.
        # Check numbered markers in temporal order using the actual sensor row.
        sensor_path = [
            (point[0] + math.cos(row[3]) * SENSOR_FORWARD_MM / MM_PER_PX,
             point[1] - math.sin(row[3]) * SENSOR_FORWARD_MM / MM_PER_PX)
            for point, row in zip(actual, traces)
        ]
        # Count actual chassis winding around the small loop. Marker proximity
        # alone is insufficient: repeated laps can still produce ordered hits
        # for markers 5 and 6. The loop center is the midpoint of those markers.
        marker5 = next(item for item in items if item.get("number") == 5)
        marker6 = next(item for item in items if item.get("number") == 6)
        loop_cx = (marker5["point_px"][0] + marker6["point_px"][0]) * 0.5
        loop_cy = (marker5["point_px"][1] + marker6["point_px"][1]) * 0.5
        loop_radius = [
            math.hypot(point[0]-loop_cx, point[1]-loop_cy)
            for point in actual
        ]
        loop_indices = [i for i, radius in enumerate(loop_radius)
                        if 35.0 <= radius <= 85.0]
        loop_segments = []
        if loop_indices:
            segment_start = previous = loop_indices[0]
            for index in loop_indices[1:]:
                if index > previous + 1:
                    loop_segments.append((segment_start, previous))
                    segment_start = index
                previous = index
            loop_segments.append((segment_start, previous))
        loop_winding_deg = 0.0
        for segment_start, segment_end in loop_segments:
            if segment_end - segment_start < 5:
                continue
            angles = np.unwrap(np.arctan2(
                [actual[i][1]-loop_cy for i in range(segment_start, segment_end+1)],
                [actual[i][0]-loop_cx for i in range(segment_start, segment_end+1)],
            ))
            winding = abs(float(angles[-1] - angles[0])) * 180.0 / math.pi
            loop_winding_deg = max(loop_winding_deg, winding)
        small_loop_revolutions = loop_winding_deg / 360.0
        small_loop_single_lap = 0.75 <= small_loop_revolutions <= 1.35
        cursor = 0
        visits = []
        marker_hit_indices = {}
        marker_diagnostics = []
        ordered_prefix = True
        for item in items:
            if item.get("number") is None:
                continue
            mx, my = item["point_px"]
            distances = [math.hypot(x-mx, y-my) for x,y in sensor_path]
            closest = min(range(len(distances)), key=distances.__getitem__) if distances else None
            marker_diagnostics.append({"marker": item["number"], "closest_distance_px": round(distances[closest], 3) if closest is not None else None, "closest_time_s": traces[closest][0]/1e6 if closest is not None else None})
            if not ordered_prefix:
                continue
            hit = next((i for i in range(cursor, len(sensor_path))
                        if math.hypot(sensor_path[i][0]-mx, sensor_path[i][1]-my) <= 12.0), None)
            if hit is None:
                ordered_prefix = False
                continue
            visits.append({
                "marker": item["number"],
                "time_s": traces[hit][0]/1e6,
                "sensor_x_px": round(sensor_path[hit][0], 3),
                "sensor_y_px": round(sensor_path[hit][1], 3),
                "distance_to_marker_px": round(math.hypot(
                    sensor_path[hit][0]-mx, sensor_path[hit][1]-my), 3),
            })
            marker_hit_indices[item["number"]] = hit
            cursor = hit + 1
        # Evaluate markers 8 and 9 only AFTER the ordered marker-7 hit.
        # Global closest approach can be misleading when the route overlaps.
        post7_marker_diagnostics = {}
        if 7 in marker_hit_indices:
            post7_start = marker_hit_indices[7]
            for marker_number in (8, 9):
                target = next((item for item in items
                               if item.get("number") == marker_number), None)
                if target is None:
                    continue
                mx, my = target["point_px"]
                post7_distances = [
                    math.hypot(x-mx, y-my)
                    for x, y in sensor_path[post7_start:]
                ]
                if post7_distances:
                    closest_offset = min(
                        range(len(post7_distances)),
                        key=post7_distances.__getitem__)
                    closest_index = post7_start + closest_offset
                    post7_marker_diagnostics[str(marker_number)] = {
                        "closest_distance_px": round(post7_distances[closest_offset], 3),
                        "closest_time_s": round(traces[closest_index][0]/1e6, 4),
                        "ordered_hit": any(
                            math.hypot(sensor_path[i][0]-mx, sensor_path[i][1]-my) <= 12.0
                            for i in range(post7_start, len(sensor_path))
                        ),
                    }
        leg_6_7_distance_px = None
        if 6 in marker_hit_indices and 7 in marker_hit_indices:
            i0, i1 = marker_hit_indices[6], marker_hit_indices[7]
            leg_6_7_distance_px = round(sum(
                math.hypot(actual[i][0]-actual[i-1][0],
                           actual[i][1]-actual[i-1][1])
                for i in range(i0+1, i1+1)), 3)
        checkpoint = "HOST CHECKPOINT 1" in run.stdout
        boundary_mode = "RIGHT" if "boundary=RIGHT" in run.stderr else "LEFT" if "boundary=LEFT" in run.stderr else "UNKNOWN"
        duration = traces[-1][0] / 1e6 if traces else 0.0
        summary[route_name] = {
            "start_placement": placement,
            "start_origin_px": [sx, sy],
            "start_lateral_from_legacy_mm": lateral_mm,
            "start_lateral_error_mm": lateral_error_mm,
            "start_forward_mm": forward_mm,
            "start_heading_image_deg": heading,
            "boundary_mode_reported": boundary_mode,
            "checkpoint_reached": checkpoint,
            "ordered_marker_visits": visits,
            "marker_6_to_7_travel_px": leg_6_7_distance_px,
            "marker_diagnostics": marker_diagnostics,
            "post_marker7_diagnostics": post7_marker_diagnostics,
            "small_loop_winding_deg": round(loop_winding_deg, 2),
            "small_loop_revolutions": round(small_loop_revolutions, 3),
            "small_loop_single_lap": small_loop_single_lap,
            "competition_route_pass": checkpoint and len(visits) == 9 and small_loop_single_lap and "BOUNDARY recovery limit" not in run.stderr,
            "ordered_markers_complete": len(visits) == 9,
            "line_lost": "BOUNDARY recovery limit" in run.stderr,
            "trace_samples": len(traces),
            "duration_s": round(duration, 3),
            "max_route_progress_fraction": round(max(progresses, default=0.0), 4),
            "final_route_progress_fraction": round(progresses[-1], 4) if progresses else 0.0,
            "mean_chassis_cross_track_error_px": round(sum(errors)/max(1,len(errors)), 3),
            "p95_chassis_cross_track_error_px": round(sorted(errors)[int(.95*(len(errors)-1))], 3) if errors else None,
            "max_chassis_cross_track_error_px": round(max(errors), 3) if errors else None,
            "samples_over_2px": sum(e > 2.0 for e in errors),
            "samples_over_4px": sum(e > 4.0 for e in errors),
            "samples_over_6px": sum(e > 6.0 for e in errors),
            "fraction_over_4px": round(sum(e > 4.0 for e in errors)/max(1,len(errors)),4),
            "fraction_over_6px": round(sum(e > 6.0 for e in errors)/max(1,len(errors)),4),
            "p95_distance_to_course_line_px": round(sorted(line_distances)[int(.95*(len(line_distances)-1))],3) if line_distances else None,
            "max_distance_to_course_line_px": round(max(line_distances),3) if line_distances else None,
            "fraction_chassis_over_2px_from_line": round(sum(d > 2.0 for d in line_distances)/max(1,len(line_distances)),4),
            "fraction_chassis_over_4px_from_line": round(sum(d > 4.0 for d in line_distances)/max(1,len(line_distances)),4),
            "fraction_chassis_over_6px_from_line": round(sum(d > 6.0 for d in line_distances)/max(1,len(line_distances)),4),
            "mean_sensor_b_reflection": round(sum(r[6] for r in traces)/max(1,len(traces)),3),
            "mean_sensor_d_reflection": round(sum(r[7] for r in traces)/max(1,len(traces)),3),
            "host_exit_code": run.returncode,
            "interpretation": "full-route closed-loop firmware host simulation; raster and plant remain provisional",
        }

        if len(reference) > 1:
            draw.line([(round(x),round(y)) for x,y in reference], fill=(255,140,0), width=2)
        if len(actual) > 1:
            draw.line([(round(x),round(y)) for x,y in actual],
                      fill=(0,160,220) if route_name=="right_route" else (220,40,140), width=3)
        draw.ellipse((gx-5,gy-5,gx+5,gy+5), outline=(0,0,0), width=2)

    (output_dir / "ordered_route_firmware_summary.json").write_text(
        json.dumps(summary, indent=2) + chr(10))
    overview.save(output_dir / "ordered_route_firmware_overlay.png")
    print("ORDERED ROUTE FIRMWARE RUN", json.dumps(summary, indent=2))
    if any(item["host_exit_code"] != 0 or item["trace_samples"] == 0
           or item["boundary_mode_reported"] != ("RIGHT" if name == "right_route" else "LEFT")
           for name, item in summary.items()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
