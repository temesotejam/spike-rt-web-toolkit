"""Derive section-wise D_ref candidates on the fixed 1->9 competition route.

The route is fixed. This tool only chooses a lateral sensor-friendly offset for
each numbered leg, with a continuity penalty between adjacent legs.
"""
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw


OFFSETS = tuple(float(x) for x in range(-4, 5))
SMOOTHNESS_PENALTY_PER_PX = 4.0


def read_csv(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def nearest_index(rows, point, start_index=0, hit_radius_px=3.0):
    x, y = point
    # Return the FIRST forward crossing within tolerance. A later lap may
    # revisit the same marker, so globally-nearest matching is incorrect.
    for i in range(start_index, len(rows)):
        distance = math.hypot(
            float(rows[i]["x_px"])-x,
            float(rows[i]["y_px"])-y,
        )
        if distance <= hit_radius_px:
            return i
    # If no direct hit exists, retain the closest forward diagnostic match.
    return min(
        range(start_index, len(rows)),
        key=lambda i: (float(rows[i]["x_px"])-x)**2 + (float(rows[i]["y_px"])-y)**2,
    )


def segment_metrics(rows, lo, hi):
    subset = rows[lo:hi+1]
    n = max(1, len(subset))
    counts = {
        state: sum(row["state"] == state for row in subset)
        for state in ("BOTH_WHITE", "BOTH_DARK", "LEFT_DARK_RIGHT_WHITE",
                      "LEFT_WHITE_RIGHT_DARK", "TRANSITION")
    }
    fractions = {key: value/n for key,value in counts.items()}
    robust = sum(int(row["robust_edge_pm1px"]) for row in subset)/n
    inside = sum(int(row["robot_center_inside_track"]) for row in subset)/n
    gradients = [float(row["abs_dD_dy_per_px"]) for row in subset]
    median_gradient = sorted(gradients)[len(gradients)//2]
    p10_gradient = sorted(gradients)[int(0.1*(len(gradients)-1))]
    score = (
        70*robust + 0.50*median_gradient + 0.70*p10_gradient
        - 45*fractions["BOTH_WHITE"] - 20*fractions["BOTH_DARK"]
        - 20*fractions["TRANSITION"]
    )
    d_values = [float(row["D"]) for row in subset]
    s_values = [float(row["S"]) for row in subset]
    return {
        "score": score,
        "sample_count": len(subset),
        "state_counts": counts,
        "robust_edge_fraction_pm1px": robust,
        "robot_center_inside_track_fraction_diagnostic_only": inside,
        "median_abs_dD_dy_per_px": median_gradient,
        "p10_abs_dD_dy_per_px": p10_gradient,
        "D_observation_median": sorted(d_values)[len(d_values)//2],
        "D_observation_p10": sorted(d_values)[int(0.1*(len(d_values)-1))],
        "D_observation_p90": sorted(d_values)[int(0.9*(len(d_values)-1))],
        "S_ref_median": sorted(s_values)[len(s_values)//2],
    }


def choose_sequence(table):
    # Dynamic programming across the eight numbered legs. Offset changes are
    # penalized to avoid abrupt lateral jumps between adjacent course sections.
    states = list(OFFSETS)
    dp = [{offset: table[0][offset]["score"] for offset in states}]
    parent = [{}]
    for leg in range(1, len(table)):
        current, links = {}, {}
        for offset in states:
            options = [
                (dp[-1][previous] - SMOOTHNESS_PENALTY_PER_PX*abs(offset-previous)
                 + table[leg][offset]["score"], previous)
                for previous in states
            ]
            value, previous = max(options)
            current[offset], links[offset] = value + table[leg][offset]["score"]*0, previous
        dp.append(current)
        parent.append(links)
    selected = [max(dp[-1], key=dp[-1].get)]
    for leg in range(len(table)-1, 0, -1):
        selected.append(parent[leg][selected[-1]])
    selected.reverse()
    return selected


def main():
    image_path, route_dir, sensor_dir, waypoint_path, output_dir = map(Path, sys.argv[1:])
    image = Image.open(image_path).convert("RGB")
    waypoints = json.loads(waypoint_path.read_text())
    route_summary = json.loads((route_dir / "competition_ordered_route.json").read_text())
    output_dir.mkdir(parents=True, exist_ok=True)
    final = {"status": "sectionwise_sensor_target_schedule_fixed_route",
             "route_order": "1->2->3->4->5->6->7->8->9",
             "smoothness_penalty_per_px": SMOOTHNESS_PENALTY_PER_PX,
             "routes": {}}
    overlay = image.copy()
    draw = ImageDraw.Draw(overlay)
    palette = [(0,120,220),(0,160,80),(220,120,0),(150,60,190),
               (0,170,170),(220,50,80),(100,100,100),(120,160,30)]

    for route_name in waypoints["routes"]:
        route_rows = read_csv(route_dir / f"{route_name}_ordered_route.csv")
        snap_records = route_summary["routes"][route_name]["waypoint_snaps"]
        numbered = [item for item in snap_records if item["number"] is not None]
        numbered.sort(key=lambda item: item["number"])
        marker_indices = []
        marker_match_errors = []
        search_from = 0
        for item in numbered:
            idx = nearest_index(route_rows, item["snapped_px"], search_from)
            row = route_rows[idx]
            distance = math.hypot(
                float(row["x_px"])-item["snapped_px"][0],
                float(row["y_px"])-item["snapped_px"][1],
            )
            # Keep the diagnostic even when the path misses a marker; do not
            # silently remap a later loop crossing to an earlier occurrence.
            if distance > 3.0:
                raise ValueError(
                    f"{route_name} marker {item['number']} has no first forward "
                    f"route crossing within 3 px (nearest={distance:.2f}px)"
                )
            marker_indices.append(idx)
            marker_match_errors.append({
                "marker": item["number"],
                "route_sample_index": idx,
                "distance_px": round(distance, 3),
            })
            search_from = idx + 1
        legs = []
        table = []
        candidate_rows = {}
        for leg_index in range(8):
            lo, hi = marker_indices[leg_index], marker_indices[leg_index+1]
            leg_table = {}
            for offset in OFFSETS:
                name = f"{route_name}_offset_{offset:+.1f}px_sensor_trace.csv"
                rows = read_csv(sensor_dir / name)
                metrics = segment_metrics(rows, lo, hi)
                leg_table[offset] = metrics
                candidate_rows[(leg_index, offset)] = rows[lo:hi+1]
            table.append(leg_table)
        selected = choose_sequence(table)

        for i, offset in enumerate(selected):
            metrics = table[i][offset]
            d_observation = metrics["D_observation_median"]
            s_ref = metrics["S_ref_median"]
            legs.append({
                "from_marker": numbered[i]["number"],
                "to_marker": numbered[i+1]["number"],
                "start_sample_index": marker_indices[i],
                "end_sample_index": marker_indices[i+1],
                "selected_lateral_offset_px": offset,
                "selected_lateral_offset_mm_provisional": offset*4.0,
                "D_observation_median": d_observation,
                "S_ref_target": 100.0,
                "S_ref_median_observed": s_ref,
                "firmware_edge_error_median": round((s_ref-100.0)/2.0,3),
                "D_observation_p10": metrics["D_observation_p10"],
                "D_observation_p90": metrics["D_observation_p90"],
                "S_ref_median_observed": metrics["S_ref_median"],
                "score": round(metrics["score"],3),
                "robust_edge_fraction_pm1px": round(metrics["robust_edge_fraction_pm1px"],4),
                "robot_center_inside_track_fraction_diagnostic_only": round(metrics["robot_center_inside_track_fraction_diagnostic_only"],4),
                "median_abs_dD_dy_per_px": round(metrics["median_abs_dD_dy_per_px"],4),
                "p10_abs_dD_dy_per_px": round(metrics["p10_abs_dD_dy_per_px"],4),
                "state_counts": metrics["state_counts"],
            })
            chosen_rows = candidate_rows[(i, offset)]
            pts = [(round(float(row["robot_x_px"])), round(float(row["robot_y_px"])))
                   for row in chosen_rows]
            if len(pts) > 1:
                draw.line(pts, fill=palette[i], width=4)
        final["routes"][route_name] = {
            "marker_matches": marker_match_errors,
            "legs": legs,
        }

    overlay_path = output_dir / "competition_route_sectionwise_targets.png"
    overlay.save(overlay_path)
    (output_dir / "competition_route_sectionwise_targets.json").write_text(
        json.dumps(final, indent=2) + chr(10))

    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for ax, route_name in zip(axes, ("left_route", "right_route")):
        legs = final["routes"][route_name]["legs"]
        x = [f'{leg["from_marker"]}->{leg["to_marker"]}' for leg in legs]
        y = [leg["firmware_edge_error_median"] for leg in legs]
        offsets = [leg["selected_lateral_offset_px"] for leg in legs]
        ax.plot(x, y, marker="o")
        for i, offset in enumerate(offsets):
            ax.annotate(f"{offset:+.0f}px", (i, y[i]), textcoords="offset points", xytext=(0,8), ha="center")
        ax.set_ylabel("Firmware edge error = (S-100)/2")
        ax.set_title(route_name)
        ax.grid(True)
    axes[-1].set_xlabel("Ordered competition leg")
    fig.tight_layout()
    fig.savefig(output_dir / "competition_route_S_ref_schedule.png", dpi=150)
    plt.close(fig)
    print("SECTIONWISE FIRMWARE EDGE TARGET", json.dumps(final, indent=2))


if __name__ == "__main__":
    main()
