"""Separate valid black-line sections from colored junction/off-course samples."""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path


def classify(profile):
    colors = {run["color"] for run in profile.get("nonwhite_runs", [])}
    if "BLACK" in colors and ({"BLUE", "RED"} & colors):
        return "BLACK_PLUS_COLOR"
    if "BLACK" in colors:
        return "BLACK_LINE"
    if {"BLUE", "RED"} & colors:
        return "COLOR_MARKING"
    return "WHITE_OR_OFF_COURSE"


def contains_zero(intervals):
    return any(start <= 0 <= end for start, end in intervals)


def main():
    source = Path(sys.argv[1])
    output = Path(sys.argv[2])
    data = json.loads(source.read_text())
    unique = {}
    for row in data["results"]:
        unique[row["section"]] = classify(row["cross_section_profile"])

    surface_counts = Counter(unique.values())
    both_white = defaultdict(Counter)
    state_counts = defaultdict(Counter)
    total_by_configuration = Counter()
    state_fields = (
        ("BOTH_WHITE", "both_white_intervals_mm"),
        ("BOTH_DARK", "both_dark_intervals_mm"),
        ("LEFT_DARK_RIGHT_WHITE", "left_dark_right_white_intervals_mm"),
        ("LEFT_WHITE_RIGHT_DARK", "left_white_right_dark_intervals_mm"),
        ("TRANSITION", "transition_intervals_mm"),
    )

    for row in data["results"]:
        surface = unique[row["section"]]
        config = f'{row["spacing_mm"]}mm_{row["footprint_px"]}px'
        total_by_configuration[config] += 1
        label = next(
            (name for name, field in state_fields if contains_zero(row[field])),
            "UNCLASSIFIED",
        )
        state_counts[config][f"{surface}:{label}"] += 1
        if label == "BOTH_WHITE":
            both_white[config][surface] += 1

    result = {
        "source": str(source),
        "status": data.get("status"),
        "unique_sections": len(unique),
        "surface_class_counts": dict(surface_counts),
        "state_at_zero_by_configuration_and_surface": {
            config: dict(state_counts[config])
            for config in sorted(total_by_configuration)
        },
        "both_white_at_zero_by_configuration_and_surface": {
            config: {
                "both_white_sections": dict(both_white[config]),
                "total_sections": 36,
            }
            for config in sorted(total_by_configuration)
        },
        "interpretation": (
            "Classification is based on the simulated 24 mm trajectory's forward "
            "sensor-row raster cross-section. It separates black line, colored "
            "markings, and white/off-course samples; it is not physical sensor validation."
        ),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + chr(10))
    print("SENSOR SECTION VALIDITY", json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
