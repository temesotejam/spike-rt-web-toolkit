#!/bin/bash
# Use the checked-in firmware directly; no candidate controller patches.
set -euo pipefail
if [ "$#" -ne 2 ]; then echo "usage: bash $0 /path/to/v6/simulation/integrated_lr /path/to/output" >&2; exit 2; fi
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
src="$(cd "$1" && pwd)"
mkdir -p "$2"; out="$(cd "$2" && pwd)"
work="$(mktemp -d)"; trap 'rm -rf "$work"' EXIT
mkdir -p "$work/simulation/integrated_lr"
ln -s "$root/apps" "$work/apps"
cp -a "$src/." "$work/simulation/integrated_lr/"
cp "$here/bridge_v6.c" "$work/simulation/integrated_lr/bridge.c"
cd "$work/simulation/integrated_lr"
python3 - <<'PY'
from pathlib import Path
p=Path('run.py');s=p.read_text()
old="extra_flags=grid_flags(candidate_post) if candidate_post in GVAR else ['-DSIM_STABLE_TANGENT=1'] if candidate_post=='post-n' else []"
assert s.count(old)==1
p.write_text(s.replace(old,"extra_flags=['-DSIM_STABLE_TANGENT=1','-DSIM_GRID_CHROMA=30','-DSIM_GRID_TIMED=1','-DSIM_GRID_FUSION=0.25']"))
PY
run(){ local name="$1"; shift; python3 run_field_suite.py --output "$out/$name" --candidates firmware:baseline --jobs 6 "$@"; }
run normal --profiles off field-soft field-observed field-distance field-vibration field-low-noise field-inverse field-chroma-mix --disturbances nominal real_a real_d
run reg-R --profiles field-branch-slip field-branch-slip-inverse --routes R --disturbances nominal real_a real_d --forwards 35 55 65
run reg-L --profiles field-branch-mirror field-branch-mirror-inverse --routes L --disturbances nominal real_a real_d --forwards 35 55 65
run holdout --profiles field-branch-holdout field-branch-holdout-inverse --routes L R --disturbances nominal real_d --forwards 40 60 --footprints 12 16 --phases 1
