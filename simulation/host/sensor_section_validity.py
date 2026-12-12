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
    grouped = defaultdict(Counter)
    total_by_configuration = Counter()
    for row in data["results"]:
        surface = unique[row["section"]]
        config = f'{row["spacing_mm"]}mm_{row["footprint_px"]}px'
        total_by_configuration[config] += 1
        if contains_zero(row["both_white_intervals_mm"]):
            grouped[config][surface] += 1

    result = {
        "source": str(source),
        "status": data.get("status"),
        "unique_sections": len(unique),
        "surface_class_counts": dict(surface_counts),
        "state_at_zero_by_configuration_and_surface": {\n            config: dict(state_grouped[config])\n            for config in sorted(total_by_configuration)\n        },\n        "both_white_at_zero_by_configuration_and_surface": {
            config: {
                "both_white_sections": dict(grouped[config]),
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
