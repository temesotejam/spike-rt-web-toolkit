#!/bin/bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
app="$(cd "$here/../../apps/assignments/Post_Line_Trace_LR" && pwd)"
tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
for mode in standalone integrated; do
    flags=()
    if [ "$mode" = integrated ]; then flags=(-DPOST_LOG_INTEGRATED); fi
    cc -std=c11 -O2 -Wall -Wextra -Werror "${flags[@]}" -I"$app" "$here/test_post_run_log.c" -o "$tmp/test"
    "$tmp/test"
done
cc -std=c11 -O2 -Wall -Wextra -Werror -I"$app" "$here/test_grid_peak.c" -lm -o "$tmp/peak"
"$tmp/peak"
cp "$here/post_usb_mock_api.h" "$tmp/host_spike.h"
for f in kernel.h kernel_cfg.h t_syslog.h spike/pup/motor.h spike/pup/colorsensor.h spike/pup/forcesensor.h spike/hub/button.h spike/hub/display.h spike/hub/speaker.h spike/hub/imu.h serial/serial.h syssvc/serial.h; do
    mkdir -p "$tmp/$(dirname "$f")"
    printf '#include "host_spike.h"\n' > "$tmp/$f"
done
cc -std=c11 -O2 -Wall -Wextra -Werror -ffunction-sections -fdata-sections -I"$tmp" -I"$app" "$here/test_post_usb_mock.c" -Wl,--gc-sections -lm -o "$tmp/usb"
"$tmp/usb" > "$tmp/example.csv"
python3 - "$tmp/example.csv" <<'PY'
import csv, sys
s=open(sys.argv[1],encoding="utf-8").read()
for marker,expected in [('DATA',11),('WAVE',52),('EVENTS',1)]:
    block=s.split('POST_'+marker+'_BEGIN\n')[1].split('POST_'+marker+'_END')[0]
    rows=list(csv.reader(block.splitlines()))
    assert len(rows)==expected+1 and all(len(row)==len(rows[0]) for row in rows),marker
    print(marker,len(rows)-1,'rows,',len(rows[0]),'columns')
assert 'POST_EXPORT_END' in s
PY
