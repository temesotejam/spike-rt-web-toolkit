"""Numerical/temporal invariants and regression audit of completed suite outputs.

The checks deliberately separate scenario success from sensor clock correctness.
The stored course and plant parameters still are hypotheses, not measurements.
"""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter,defaultdict
import numpy as np
from PIL import Image
from fidelity_v4 import refine_optical_surface
from run import raster,Model,footprint
import tempfile

HERE=Path(__file__).resolve().parent

def geometry_test():
    rows=[]
    with tempfile.TemporaryDirectory() as tmp:
        out=Path(tmp)
        for width in [16,20,24]:
            base,geo,_=raster(out,False,Model(line_width_mm=width))
            for factor,area in [(2,False),(4,False),(2,True),(4,True)]:
                path=refine_optical_surface(base,geo,HERE/'post-line-trace-course.json',out,factor,width,area=area)
                im=np.array(Image.open(path))
                assert im.shape[:2]==((719-1)*factor+1,(1058-1)*factor+1)
                for route,g in geo.items():
                    # White strip through a grid cell, away from coloured circles.
                    y=int(round((g['ys'][1]+g['ys'][2])*factor*.5))
                    x=g['xs'][1]; step=4/factor
                    a=int(round((x-10)*factor)); b=int(round((x+10)*factor))+1
                    black=1-im[y,a:b,0]/255. if area else (im[y,a:b]==0).all(1)
                    xx=np.arange(a,b)/factor*4
                    measured=float(np.sum(black))*step
                    centre=float(np.sum(xx*black)/np.sum(black))
                    assert abs(measured-width)<=(.03 if area else step+1e-8)
                    assert abs(centre-x*4)<=(.03 if area else step/2+1e-8)
                    rows.append(("area" if area else "point",width,step,route,measured,centre-x*4))
    return rows

def summarize(root,out):
    old=list(csv.DictReader((HERE/'validation_stability_v3_enhanced.csv').open()))
    baseline={(r['suite'].replace('stable-','fidelity-',1),r['case']):r for r in old}
    rows=[]
    for p in sorted(root.glob('*/summary.json')):
        suite=p.parent.name
        for r in json.loads(p.read_text())['cases']:
            frames=r.get('sensor_audit',{})
            for k,a in frames.items():
                side='B' if k=='L' else 'D';params=r['parameters']
                delay=1000*float(params['HOST_SENSOR_DELAY_'+side+'_MS'])
                period=1000*float(params['HOST_SENSOR_PERIOD_'+side+'_MS'])
                assert a['future_reads']==0,(suite,r['case_key'],a)
                if a['reads']:
                    assert a['min_age_us']>=delay,(suite,r['case_key'],a)
                    assert a['max_age_us']<delay+period,(suite,r['case_key'],a)
            result=r['result'] or {};cross=r['accepted_crossings']
            log=(p.parent/(r['case_key']+'.log')).read_text()
            stop_evidence=next((line for line in log.splitlines()[::-1] if ('BOUNDARY recovery limit' in line or 'ROUTE crossing failed' in line or 'ROUTE distance switch failed' in line)), '')
            yaw=max((x['heading_error_deg'] for x in cross),default=None)
            old=baseline.get((suite.replace('area-','fidelity-',1),r['case_key']),{})
            rows.append(dict(suite=suite,case=r['case_key'],route=r['route'],
               front_ok=int(r['first_ok']),navigation_ok=int(r['navigation_success']),
               contact_audit_ok=int(r['success']),strict_red_time_ok=int(r['success'] and r['red_touch_by_detection']),
               reason=result.get('reason','no_red'),stop_evidence=stop_evidence,events='/'.join(map(str,r['events'])),
               grid_x=result.get('nx'),grid_y=result.get('ny'),retries=result.get('retries'),
               finish_s=result.get('time'),goal_margin_mm=r['goal_margin_mm'],
               grid_clear=int(r['grid_cup_clear']),red_touch_by_detection=r['red_touch_by_detection'],
               max_true_grid_yaw_deg=yaw,all_true_grid_yaw_le_1_deg=int(len(cross)==7 and yaw is not None and yaw<=1),
               max_outside_footprint_s=(r['optical_coverage'] or {}).get('longest_both_outside_main_footprint_s'),
               left_repeated=int(frames.get('L',{}).get('repeated_reads',0)),right_repeated=int(frames.get('R',{}).get('repeated_reads',0)),
               left_reads=int(frames.get('L',{}).get('reads',0)),right_reads=int(frames.get('R',{}).get('reads',0)),
               left_max_age_us=frames.get('L',{}).get('max_age_us'),right_max_age_us=frames.get('R',{}).get('max_age_us'),
               old_ok=old.get('contact_audit_ok'),old_finish_s=old.get('finish_s')))
    if not rows:raise ValueError('No completed cases')
    out.parent.mkdir(parents=True,exist_ok=True)
    with out.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    main_names={k[0] for k in baseline}
    groups=defaultdict(list)
    for r in rows:groups['point-primary' if r['suite'] in main_names else 'area-primary' if r['suite'].startswith('area-') and r['suite'].replace('area-','fidelity-',1) in main_names else r['suite']].append(r)
    for g,rs in groups.items():
        print(g,len(rs),'front',sum(r['front_ok'] for r in rs),'pass',sum(r['contact_audit_ok'] for r in rs),
              'red-time pass',sum(r['strict_red_time_ok'] for r in rs),'true yaw <=1 all seven',sum(r['all_true_grid_yaw_le_1_deg'] for r in rs),
              'L/R',[(route,len(z),sum(x['contact_audit_ok'] for x in z)) for route in ('L','R') if (z:=[x for x in rs if x['route']==route])])
    return rows

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--input',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--geometry-test',action='store_true');a=p.parse_args()
    if a.geometry_test:
        for r in geometry_test():print('surface,width_mm,spacing_mm,route,realized_width_mm,center_error_mm',*r)
    if a.input:summarize(a.input,a.output)
