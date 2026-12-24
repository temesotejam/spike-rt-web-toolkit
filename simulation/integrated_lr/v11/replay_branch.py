"""10 Hz observational replay. This is NOT a reconstructed closed-loop run:
no interpolation, no hidden ground truth, and no claim of 100 Hz parity.
Shows why allowing blue before verified arc progression can advance V10."""
import csv, pathlib
from math import remainder
p=pathlib.Path(__file__).parent/'v10_l_measured.csv'
r=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(p.open())]
e2=next(x for x in r if x['route_state']==2)
e3=next(x for x in r if x['route_state']==3)
e4=next(x for x in r if x['route_state']==4)
print('V10 observed state 2/3/4 (ms):',*[int(x['elapsed_ms']) for x in (e2,e3,e4)])
print('distance from e2 to e3:',e3['odom_distance_mm']-e2['odom_distance_mm'])
level=0; at3=0; stop=None
for x in r:
    t=x['elapsed_ms']
    if t<e2['elapsed_ms']:continue
    d=x['odom_distance_mm']-e2['odom_distance_mm']
    dy=remainder(-(x['imu_yaw_x10']-e2['imu_yaw_x10'])/10,360)
    de=remainder(-(x['wheel_yaw_deg']-e2['wheel_yaw_deg']),360)
    # Canonical L target edge; actual 10 Hz record cannot reconstruct settling.
    edge=x['norm_right_x10']<=450 and x['norm_left_x10']>=700 and not x['recovery'] and 6 not in (x['color_left'],x['color_right'])
    if level==0 and d>=90 and dy>=12 and de>=8 and edge:level=1
    if level==1 and d>=250 and dy>=27 and de>=20 and edge:level=2
    if t==e3['elapsed_ms']: at3=level; print('at wrong blue: canonical gyro/encoder delta',dy,de,'tier',level)
    if (level==0 and d>620) or (level<2 and (d>950 or t-e2['elapsed_ms']>14500)):
        stop=(t,d,dy,de,level);break
assert at3==0
assert stop and stop[-1]<2
print('guard projection: event 3 blocked, conservative stop at',stop)
