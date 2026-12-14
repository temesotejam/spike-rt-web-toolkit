"""Build the approved 1->9 competition route from ordered raster waypoints.

Unlike the earlier fixture oracle, this planner never solves an unconstrained
start-to-goal shortcut. It solves each consecutive ordered waypoint leg and
joins them in the declared competition order.
"""
import csv
import heapq
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw


NEIGHBORS = (
    (-1, -1, math.sqrt(2)), (0, -1, 1.0), (1, -1, math.sqrt(2)),
    (-1, 0, 1.0),                         (1, 0, 1.0),
    (-1, 1, math.sqrt(2)),  (0, 1, 1.0),  (1, 1, math.sqrt(2)),
)


def zhang_suen_thinning(binary):
    """Reduce thick raster markings to a one-pixel centerline skeleton."""
    image = (binary > 0).astype(np.uint8)
    changed = True
    while changed:
        changed = False
        for phase in (0, 1):
            p2 = image[:-2, 1:-1]
            p3 = image[:-2, 2:]
            p4 = image[1:-1, 2:]
            p5 = image[2:, 2:]
            p6 = image[2:, 1:-1]
            p7 = image[2:, :-2]
            p8 = image[1:-1, :-2]
            p9 = image[:-2, :-2]
            center = image[1:-1, 1:-1]
            neighbors = (p2, p3, p4, p5, p6, p7, p8, p9)
            count = sum(neighbors)
            transitions = sum(
                ((neighbors[i] == 0) & (neighbors[(i + 1) % 8] == 1))
                for i in range(8)
            )
            if phase == 0:
                condition_a = (p2 * p4 * p6) == 0
                condition_b = (p4 * p6 * p8) == 0
            else:
                condition_a = (p2 * p4 * p8) == 0
                condition_b = (p2 * p6 * p8) == 0
            remove = (
                (center == 1) & (count >= 2) & (count <= 6)
                & (transitions == 1) & condition_a & condition_b
            )
            if np.any(remove):
                center[remove] = 0
                changed = True
    return image.astype(bool)


def snap(mask, point, radius=24):
    x, y = map(int, point)
    if 0 <= x < mask.shape[1] and 0 <= y < mask.shape[0] and mask[y, x]:
        return (x, y), 0.0
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            px, py = x + dx, y + dy
            if 0 <= px < mask.shape[1] and 0 <= py < mask.shape[0] and mask[py, px]:
                d = math.hypot(dx, dy)
                if best is None or d < best[0]:
                    best = (d, px, py)
    if best is None:
        raise ValueError(f"No black/blue route pixel near waypoint {point}")
    if best[0] > 12:
        raise ValueError(f"Waypoint {point} snaps {best[0]:.1f}px; anchor needs review")
    return (best[1], best[2]), best[0]


def ordered_astar(mask, clearance, blue, start, goal, edge_weight=0.0, blue_penalty=0.0, start_direction=None, direction_cos=0.95):
    h, w = mask.shape
    si, gi = start[1] * w + start[0], goal[1] * w + goal[0]
    queue = [(math.hypot(goal[0]-start[0], goal[1]-start[1]), 0.0, si)]
    costs, parent = {si: 0.0}, {}
    while queue:
        _, cost, index = heapq.heappop(queue)
        if cost != costs.get(index):
            continue
        if index == gi:
            break
        x, y = index % w, index // w
        for dx, dy, step in NEIGHBORS:
            if index == si and start_direction is not None:
                dn = max(1e-9, math.hypot(start_direction[0], start_direction[1]))
                projection = (dx*start_direction[0] + dy*start_direction[1]) / dn
                if projection < direction_cos:
                    continue
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h and mask[ny, nx]):
                continue
            # Prefer the middle of the raster line band, but allow a smooth
            # edge-following path. Blue connector pixels remain traversable.
            edge_cost = edge_weight / max(0.5, float(clearance[ny, nx]))
            color_cost = blue_penalty if blue[ny, nx] else 0.0
            new_cost = cost + step * (1.0 + edge_cost + color_cost)
            ni = ny * w + nx
            if new_cost < costs.get(ni, float("inf")):
                costs[ni] = new_cost
                parent[ni] = index
                heuristic = math.hypot(goal[0]-nx, goal[1]-ny)
                heapq.heappush(queue, (new_cost + heuristic, new_cost, ni))
    if gi not in costs:
        raise ValueError(f"No ordered route leg from {start} to {goal}")
    path, cursor = [], gi
    while cursor != si:
        path.append((cursor % w, cursor // w))
        cursor = parent[cursor]
    path.append(start)
    path.reverse()
    return path


def smooth(points, radius=3):
    p = np.asarray(points, dtype=float)
    out = p.copy()
    for i in range(radius, len(p)-radius):
        out[i] = np.mean(p[i-radius:i+radius+1], axis=0)
    return out


def resample(points, step=1.0):
    delta = np.diff(points, axis=0)
    lengths = np.hypot(delta[:, 0], delta[:, 1])
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    if cumulative[-1] <= 0:
        raise ValueError("Empty route")
    distances = np.arange(0, cumulative[-1], step)
    if not len(distances) or distances[-1] < cumulative[-1]:
        distances = np.append(distances, cumulative[-1])
    return np.column_stack((
        np.interp(distances, cumulative, points[:, 0]),
        np.interp(distances, cumulative, points[:, 1]),
    ))


def main():
    image_path, waypoints_path, output_dir = map(Path, sys.argv[1:])
    image = Image.open(image_path).convert("RGB")
    rgb = np.asarray(image)
    black = np.all(rgb == (0, 0, 0), axis=2)
    blue = np.all(rgb == (21, 112, 184), axis=2)
    traversable = black | blue
    mask = zhang_suen_thinning(traversable)
    clearance = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    definitions = json.loads(waypoints_path.read_text())
    semantics = definitions.get("route_semantics", {})
    expected_order = list(range(1, 10))
    if semantics.get("marker_order") != expected_order:
        raise ValueError("Competition route marker order must be 1->2->...->9")
    output_dir.mkdir(parents=True, exist_ok=True)

    overview = image.copy()
    draw = ImageDraw.Draw(overview)
    all_routes = {}
    for route_name, items in definitions["routes"].items():
        numbered = [item.get("number") for item in items if item.get("number") is not None]
        if numbered != expected_order:
            raise ValueError(f"{route_name} numbered waypoint order is {numbered}, expected {expected_order}")
        markers = {item.get("number"): item for item in items if item.get("number") is not None}
        if markers[5]["name"] != "small_loop_bottom" or markers[6]["name"] != "small_loop_top":
            raise ValueError(f"{route_name}: markers 5 and 6 must be small-loop bottom and top")
        snapped = []
        snap_records = []
        for item in items:
            point, error = snap(mask, item["point_px"])
            snapped.append(point)
            snap_records.append({
                "name": item["name"],
                "number": item.get("number"),
                "requested_px": item["point_px"],
                "snapped_px": list(point),
                "snap_error_px": round(error, 3),
            })

        full = []
        leg_metrics = []
        for i in range(len(snapped)-1):
            preferred = None
            if items[i]["name"] == "small_loop_exit_junction":
                preferred = (snapped[i+1][0]-snapped[i][0], snapped[i+1][1]-snapped[i][1])
            leg = ordered_astar(mask, clearance, blue, snapped[i], snapped[i+1], start_direction=preferred)
            if full and leg[0] == full[-1]:
                leg = leg[1:]
            full.extend(leg)
            leg_metrics.append({
                "from": items[i]["name"],
                "to": items[i+1]["name"],
                "raster_points": len(leg),
                "length_px": round(sum(
                    math.hypot(leg[j][0]-leg[j-1][0], leg[j][1]-leg[j-1][1])
                    for j in range(1, len(leg))), 3),
            })

        points = resample(smooth(full))
        csv_path = output_dir / f"{route_name}_ordered_route.csv"
        with csv_path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["sample_index", "x_px", "y_px", "heading_image_deg"])
            for i, (x, y) in enumerate(points):
                before, after = points[max(0, i-2)], points[min(len(points)-1, i+2)]
                heading = math.degrees(math.atan2(after[1]-before[1], after[0]-before[0]))
                writer.writerow([i, round(float(x), 3), round(float(y), 3), round(heading, 3)])

        color = (220, 35, 125) if route_name == "left_route" else (0, 150, 210)
        xy = [(int(round(x)), int(round(y))) for x, y in points]
        draw.line(xy, fill=color, width=3)
        # Place small direction arrows only on smooth portions, never at
        # waypoint junctions where two branches can make an arrow look detached.
        waypoint_xy = np.asarray(snapped, dtype=float)
        for arrow_i in range(55, len(points)-10, 110):
            if np.min(np.linalg.norm(waypoint_xy-points[arrow_i], axis=1)) < 28.0:
                continue
            p0 = points[arrow_i-6]
            p1 = points[arrow_i+6]
            vx, vy = p1[0]-p0[0], p1[1]-p0[1]
            norm = max(1e-9, math.hypot(vx, vy))
            ux, uy = vx/norm, vy/norm
            px, py = -uy, ux
            tip = (int(round(points[arrow_i,0]+ux*5)), int(round(points[arrow_i,1]+uy*5)))
            base = (int(round(points[arrow_i,0]-ux*4)), int(round(points[arrow_i,1]-uy*4)))
            triangle = [tip,
                (int(round(base[0]+px*3)), int(round(base[1]+py*3))),
                (int(round(base[0]-px*3)), int(round(base[1]-py*3)))]
            draw.polygon(triangle, fill=color)
        for item, point in zip(items, snapped):
            x, y = point
            if item.get("number") is not None:
                draw.ellipse((x-11, y-11, x+11, y+11), fill=(255,255,255), outline=color, width=2)
                draw.text((x-4, y-7), str(item["number"]), fill=(0,0,0))
        all_routes[route_name] = {
            "waypoint_snaps": snap_records,
            "legs": leg_metrics,
            "sample_count": len(points),
            "length_px": round(sum(
                math.hypot(points[i,0]-points[i-1,0], points[i,1]-points[i-1,1])
                for i in range(1,len(points))), 3),
            "route_csv": csv_path.name,
        }

    overview_path = output_dir / "competition_ordered_route.png"
    overview.save(overview_path)
    summary = {
        "status": "ordered_waypoint_route_on_skeleton_centerline",
        "path_planning_raster": "Zhang-Suen one-pixel skeleton of black+blue course markings",
        "source_waypoints": str(waypoints_path),
        "course_image_size_px": list(image.size),
        "route_order": "1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 8 -> 9",
        "route_semantics": semantics,
        "traversable_colors": ["black", "blue"],
        "skeletonized_before_path_search": True,
        "direction_arrows": "shown every 90 route samples",
        "routes": all_routes,
        "limitations": [
            "Waypoint coordinates were transcribed from the user-approved route illustration.",
            "Marker 5 is the bottom of the SMALL loop; marker 6 is its top.",
            "The small loop is completed before exiting toward marker 7; the large loop is not fully circumnavigated.",
            "Raster snapping and A* only connect consecutive ordered waypoints; route sequence is fixed.",
            "The output is a geometric reference, not a dynamic or closed-loop robot trajectory.",
            "Image-to-mm scale and exact sensor mounting calibration remain provisional."
        ],
    }
    (output_dir / "competition_ordered_route.json").write_text(
        json.dumps(summary, indent=2) + chr(10))
    print("ORDERED COMPETITION ROUTE", json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
