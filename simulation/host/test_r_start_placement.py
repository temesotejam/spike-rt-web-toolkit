"""R-only start position sweep. No controller changes; longitudinal offsets
are setup tolerance tests, not a recommendation to advance past start marks."""
import argparse,json,statistics,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import check_lr_competition as harness
import test_temporal_distance_control as trial
from check_route_imu import prepare_headers
import test_calibrated_sensor_model as sens
def main():
    p=argparse.ArgumentParser();p.add_argument('--app',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--mode',choices=['screen','validate'],default='screen');p.add_argument('--workers',type=int,default=8)
    p.add_argument('--centers',nargs='+',type=float,default=[0,28,32])
    a=p.parse_args();out=a.output;out.parent.mkdir(parents=True,exist_ok=True)
    configs=['baseline','temporal025']
    profiles=[sens.DEFAULT] if a.mode=='screen' else list(sens.PROFILES)
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);prepare_headers(w);harness.prepare_rasters(w)
        exes={(c,p):trial.base.compile_app(a.app.resolve(),w,c,p) for c in configs for p in profiles}
        tasks=[]
        def add(c,p,lat,fwd,heading,label,opts=None):
            e={**sens.env(p,3.5,.2),'HOST_START_LATERAL_MM':str(lat),'HOST_START_FORWARD_MM':str(fwd),'HOST_START_HEADING_DEG':str(heading),**(opts or {})}
            tasks.append((c,p,lat,fwd,heading,label,e))
        for c,p in exes:
            if a.mode=='screen':
                for lat in range(-8,45,4):add(c,p,lat,0,0,'transverse')
                for lat in (0,20,24,28,32,36):
                    for forward in (-30,-15,10,20):add(c,p,lat,forward,0,'longitudinal')
            else:
                # Tolerance around candidate placement vs historical nominal.
                for center in a.centers:
                    for lat,heading,fwd in [(0,0,0),(-4,0,0),(4,0,0),(0,-3,0),(0,3,0),(0,0,-15),(-3,-3,-10),(3,3,0)]:
                        add(c,p,center+lat,fwd,heading,f'center_{center:g}')
                    if p==sens.DEFAULT:
                        for options,label in [
                           ({'HOST_OPTICAL_SIGMA_MM':'2.5'},'narrow'),
                           ({'HOST_OPTICAL_SIGMA_MM':'4.5'},'wide'),
                           ({'HOST_WHEEL_SCALE_L':'0.99','HOST_WHEEL_SCALE_R':'1.01'},'wheel_skew'),
                           ({'HOST_WHEEL_SCALE_L':'1.01','HOST_WHEEL_SCALE_R':'0.99'},'wheel_skew_reverse'),
                           ({'HOST_GYRO_DRIFT_DPS':'0.3'},'gyro_drift'),
                           ({'HOST_GYRO_DROPOUT_START_S':'2','HOST_GYRO_DROPOUT_LENGTH_S':'1'},'gyro_dropout'),
                        ]:add(c,p,center,0,0,f'center_{center:g}_{label}',options)
        result=[]
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            fs={pool.submit(harness.run,exes[c,p],'width20','right_route',label,e):(c,p,lat,fwd,hd,label) for c,p,lat,fwd,hd,label,e in tasks}
            for i,f in enumerate(as_completed(fs),1):
                c,p,lat,fwd,hd,label=fs[f];result.append(dict(controller=c,profile=p,lateral_mm=lat,forward_mm=fwd,heading_deg=hd,label=label,**f.result()))
                if i%20==0: print('PROGRESS',i,len(tasks),flush=True)
        result.sort(key=lambda z:(z['controller'],z['profile'],z['label'],z['lateral_mm'],z['forward_mm'],z['heading_deg']))
        out.write_text(json.dumps(dict(mode=a.mode,results=result),indent=2))
        for c in configs:
            z=[i for i in result if i['controller']==c]
            print(c,len([i for i in z if i['ok']]),len(z),flush=True)
            for i in z:
                if a.mode=='screen' and i['label']=='transverse':
                    print(i['lateral_mm'],i['ok'],i['time'],i.get('startup'),i.get('ordered'),flush=True)
            if a.mode=='validate':
                for ce in a.centers:
                    q=[i for i in z if i['label']==f'center_{ce:g}' or i['label'].startswith(f'center_{ce:g}_')]
                    ok=[i for i in q if i['ok']]
                    print('center',ce,len(ok),len(q),statistics.median(i['time'] for i in ok) if ok else None,flush=True)
if __name__=='__main__':main()
