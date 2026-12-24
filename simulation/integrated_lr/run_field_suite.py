"""Parallel, paired field-data model stress test. All code is host-only."""
import argparse, concurrent.futures, csv, json, os, tempfile
from pathlib import Path
from dataclasses import replace
import numpy as np
from run import HERE,DEFAULT_APP,DEFAULT_POST,Model,compile_host,raster,reference_paths,run
from fidelity_v4 import refine_optical_surface

def main():
    a=argparse.ArgumentParser()
    a.add_argument('--app',type=Path,default=DEFAULT_APP)
    a.add_argument('--post',type=Path,default=DEFAULT_POST)
    a.add_argument('--output',type=Path,required=True)
    a.add_argument('--jobs',type=int,default=6)
    a.add_argument('--profiles',nargs='+',default=['off','field-soft','field-observed','field-inverse','field-noise','field-distance'])
    a.add_argument('--candidates',nargs='+',default=['firmware','v3','field-260','field-300','field-340'])
    a.add_argument('--disturbances',nargs='+',default=['nominal','real_a','real_d'])
    a.add_argument('--forwards',nargs='+',type=float,default=[80])
    a.add_argument('--controller-forward',type=float,default=None,help='defaults to physical mounting, override for mismatch test')
    a.add_argument('--footprints',nargs='+',type=float,default=[14])
    a.add_argument('--candidate-post',default='post-n')
    a.add_argument('--routes',nargs='+',choices=['L','R'],default=['L','R'])
    a.add_argument('--phases',nargs='+',type=int,default=[0])
    o=a.parse_args()
    if any(not 0<=p<=15 for p in o.phases):a.error('sensor phase must be 0..15')
    out=o.output.resolve();out.mkdir(parents=True,exist_ok=True)
    model=Model(profile='enhanced',front_extra_mm=5,optical_factor=2,event_sensor=True,area_surface=True)
    base,geo,wp=raster(out,False,model);refs=reference_paths(out)
    refine_optical_surface(base,geo,HERE/'post-line-trace-course.json',out,2,20,False,True)
    def job(c,exe,profile,route,dist,forward,spot,phase):
        path=out/c/profile
        if phase:path=path/f"phase-{phase}"
        path.mkdir(parents=True,exist_ok=True)
        for file in ('course.ppm','optical_surface.ppm'):
            try:(path/file).symlink_to(out/file)
            except FileExistsError:pass
        m=replace(model,field_profile=profile,sensor_phase=phase)
        r=run(exe,path,base,geo,wp,refs,route,forward,o.controller_forward or forward,dist,9,0,spot,24,m)
        p=path/(r['case_key']+'.stdout')
        z=np.array([[float(x) for x in l.split(',')[1:]] for l in p.read_text().splitlines() if l.startswith('FIELDTRACE,')])
        red=r.get('red'); re=r.get('result') or {}
        # The preceding FIELDTRACE is within about 100 ms of detection,
        # or of an early failure. Do not count incomplete front as a success.
        t=float(z[-1,0]/1000) if len(z) else None
        row=dict(candidate=c,profile=profile,route=route,disturbance=dist,forward=forward,footprint=spot,sensor_phase=phase,front_ok=r['first_ok'],
                 front_t=t,dist_mm=float(z[-1,1]) if len(z) else None,
                 speed_avg=float(z[:,2].mean()) if len(z) else None,
                 time_above_200_s=float((z[:,2]>200).sum()*.1) if len(z) else None,
                 cmd_avg=float(np.mean((z[:,4]+z[:,5])/2)) if len(z) else None,
                 recovery_samples=int(z[:,10].sum()) if len(z) else None,
                 core_straight_speed=float(z[(z[:,1]>=350)&(z[:,1]<=1100),2].mean()) if len(z) and ((z[:,1]>=350)&(z[:,1]<=1100)).any() else None,
                 core_cmd_delta=float(np.abs(np.diff(z[(z[:,1]>=350)&(z[:,1]<=1100),4:6].mean(axis=1))).mean()) if len(z) and ((z[:,1]>=350)&(z[:,1]<=1100)).sum()>1 else None,
                 core_speed_delta=float(np.abs(np.diff(z[(z[:,1]>=350)&(z[:,1]<=1100),2])).mean()) if len(z) and ((z[:,1]>=350)&(z[:,1]<=1100)).sum()>1 else None,
                 first20_speed=float(z[z[:,0]<20000,2].mean()) if len(z) else None,
                 events='-'.join(map(str,r['events'])),markers=r['markers'],lap=r['lap'],
                 branch_tier2='FIELD_BRANCH curvature confirmed tier=2' in (path/(r['case_key']+'.log')).read_text(),
                 branch_rejected='FIELD_BRANCH insufficient curvature' in (path/(r['case_key']+'.log')).read_text(),
                 cross_truth_ok=r['cross_truth_ok'],
                 accepted_crossings=len(r['accepted_crossings']),
                 max_heading_error_deg=max((v['heading_error_deg'] for v in r['accepted_crossings']),default=None),
                 success=r['success'],red_touch_by_detection=r['red_touch_by_detection'],grid_cup_clear=r['grid_cup_clear'],
                 finish_s=re.get('time'),reason=re.get('reason'),nx=re.get('nx'),ny=re.get('ny'),
                 retries=re.get('retries'),margin_mm=r['goal_margin_mm'])
        print('FIELD',row,flush=True)
        return row
    with tempfile.TemporaryDirectory() as tmp:
        exe={}
        for c in o.candidates:
            w=Path(tmp)/c;w.mkdir()
            front,sep,post=c.partition(':')
            if not sep:post='baseline' if c=='firmware' else o.candidate_post
            front='baseline' if front=='firmware' else 'front-u' if front=='v3' else front
            exe[c]=compile_host(o.app.resolve(),o.post.resolve(),w,0,front,post)
        with concurrent.futures.ThreadPoolExecutor(max_workers=o.jobs) as pool:
            fs=[pool.submit(job,c,exe[c],p,r,d,f,s,phase) for c in o.candidates for p in o.profiles for r in o.routes for d in o.disturbances for f in o.forwards for s in o.footprints for phase in o.phases]
            rows=[]
            for fu in concurrent.futures.as_completed(fs):
                rows.append(fu.result())
                with (out/'results.csv').open('w',newline='') as file:
                    writer=csv.DictWriter(file,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
if __name__=='__main__':main()
