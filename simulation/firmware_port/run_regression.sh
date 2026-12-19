#!/bin/bash
# Run against a checkout of the frozen integrated simulation branch.
set -euo pipefail
if [ "$#" -ne 2 ]; then
    echo "usage: bash run_regression.sh /path/to/integrated/simulation/integrated_lr /path/to/output" >&2
    exit 2
fi
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
src="$(cd "$1" && pwd)"
mkdir -p "$2"; out="$(cd "$2" && pwd)"
work="$(mktemp -d)"; trap 'rm -rf "$work"' EXIT
cp -a "$src/." "$work/"
cp "$here/bridge.c" "$work/bridge.c"
front="$root/apps/assignments/PID_Line_Tracer_V2_G_Field"
post="$root/apps/assignments/Post_Line_Trace_LR/Post_Line_Trace_LR.c"
run(){ local name="$1"; shift; python "$work/run.py" --app "$front" --post "$post" --output "$out/$name" --front-policy 0 --policy 9 "$@" --require-all; }
run old --forward 35 45 55 65 --disturbances nominal compound inverse postlight
run mount --forward 50 60 --controller-forward 55 --disturbances nominal compound inverse
run real --forward 55 --disturbances real_a real_b real_c real_d real_e real_f real_g real_h real_i real_j
run hold --forward 50 55 60 --controller-forward 55 --disturbances real_k real_l real_m real_n
run unseen --forward 50 55 60 --controller-forward 55 --disturbances real_o real_p
run qrst --forward 50 55 60 --controller-forward 55 --disturbances real_q real_r real_s real_t
run uvwx --forward 50 55 60 --controller-forward 55 --disturbances real_u real_v real_w real_x
