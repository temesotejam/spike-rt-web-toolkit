"""Extract unique complete CSV rows from the user's partial post-run exports.
Input files are passed explicitly; no guessing or interpolation of missing rows.
Only reduced numeric fields are persisted for reproducible field analysis."""
import csv, sys, pathlib, math, statistics
out=pathlib.Path(sys.argv[1]); rows={}
for name in sys.argv[2:]:
    lines=pathlib.Path(name).read_text().splitlines()
    header=next((l.split(',') for l in lines if l.startswith('elapsed_ms,')),None)
    if header is None: continue
    for line in lines:
        s=line.split(',')
        if len(s)!=len(header):continue
        try:r=dict(zip(header,map(int,s)))
        except ValueError:continue
        t=r['elapsed_ms']
        if t in rows:assert rows[t]==r, f'conflicting duplicate {t}'
        rows[t]=r
rows=[rows[t] for t in sorted(rows)]
assert len(rows)==628
offset=rows[0]['right_count_deg']-rows[0]['left_count_deg']
fields='elapsed_ms odom_x_mm odom_y_mm odom_distance_mm imu_yaw_x10 wheel_yaw_deg norm_left_x10 norm_right_x10 color_left color_right route_state corner_count corner_turning gain_mode recovery speed_mm_s motor_left motor_right battery_mv battery_ma'.split()
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
    for r in rows:
        r['wheel_yaw_deg']=round((r['right_count_deg']-r['left_count_deg']-offset)*88/2/144,4)
        w.writerow({k:r[k] for k in fields})
print('complete',len(rows),'missing',678-len(rows),'yaw RMSE',math.sqrt(statistics.mean((r['wheel_yaw_deg']-r['imu_yaw_x10']/10)**2 for r in rows)))
