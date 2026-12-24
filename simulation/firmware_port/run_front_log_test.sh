#!/bin/bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
app="$(cd "$here/../../apps/assignments/PID_Line_Tracer_V2_G_Field" && pwd)"
tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
cp "$here/post_usb_mock_api.h" "$tmp/host_spike.h"
for f in kernel.h kernel_cfg.h t_syslog.h spike/pup/motor.h spike/pup/colorsensor.h spike/pup/forcesensor.h spike/hub/button.h spike/hub/battery.h spike/hub/display.h spike/hub/speaker.h spike/hub/imu.h spike/hub/light.h serial/serial.h syssvc/serial.h; do
    mkdir -p "$tmp/$(dirname "$f")"
    printf '#include "host_spike.h"\n' > "$tmp/$f"
done
cc -std=c11 -O2 -Werror=implicit-function-declaration -ffunction-sections -fdata-sections -I"$tmp" -I"$app" "$here/test_front_usb_mock.c" -Wl,--gc-sections -lm -o "$tmp/usb"
"$tmp/usb" > "$tmp/ex.csv"
python3 - "$tmp/ex.csv" <<'PY'
import csv,sys
s=open(sys.argv[1]).read()
rows=list(csv.reader(x for x in s.split('DATA_BEGIN\n',1)[1].split('DATA_END',1)[0].splitlines() if x and not x.startswith('#')))
assert len(rows)==630
assert all(len(x)==64 for x in rows)
assert rows[0][-6:]==['battery_mv','battery_ma','route_state','corner_count','gain_mode','corner_turning']
assert rows[1][-6:]==['7800','120','2','1','0','0']
assert rows[-1][-6:]==[str(7800-628%100),str(120+628%50),'2','1','0','0']
assert '# PID_LINE_TRACER_V2_EXPORT,9' in s and '# POWER_DIAGNOSTIC,log_hz=10,export=after_run' in s
assert [int(x[0]) for x in rows[1:]]==list(range(0,62900,100))
assert rows[1][1:9]==['4','72','42','46','51','707','750','774']
print('front CSV: 629 rows x 64 columns, partial writes, failure/retry: PASS')
PY
