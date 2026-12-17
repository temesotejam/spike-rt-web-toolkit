"""Simulation-only comparison using reported successful white/black pairs.
No raw spatial sweep or chromatic calibration has been measured for this study.
Temporary firmware copies replace only saved default calibration constants, to
represent successful calibration, rather than simulating the calibration motion.
"""
import argparse, csv, json, math, os, re, statistics, subprocess, tempfile
from pathlib import Path
import numpy as np
from concurrent.futures import ThreadPoolExecutor, as_completed
import check_lr_competition as harness
from check_route_imu import prepare_headers
HOST=Path(__file__).resolve().parent
CONFIG=json.loads((HOST/'calibrated_sensor_profiles.json').read_text())
PROFILES=CONFIG['profiles']; DEFAULT=next(iter(PROFILES))
def response(offset,sigma,halo):
    def kernel(s):
        s=s/4; r=int(math.ceil(s*4)); ix=np.arange(-r,r+1); w=np.exp(-.5*(ix/s)**2);return w/w.sum()
    x=np.arange(-40,41)*4
    strip=(np.abs(x)<=8).astype(float)
    v=(1+halo)*np.convolve(strip,kernel(sigma),mode='same')-halo*np.convolve(strip,kernel(sigma*2.4),mode='same')
    return np.interp(np.asarray(offset),x,v)
def fit():
    d=CONFIG['illustration_only']; xs=d['offset_mm']; ys=np.array(d['blackness_relative'])
    # Coarse grid only: the source is a sketch, not empirical measurements.
    _,sigma,halo=min((float(np.mean((response(xs,s,h)/response([0],s,h)[0]-ys)**2)),s,h)
                    for s in np.arange(1,10.1,.5) for h in np.arange(0,.71,.1))
    return round(float(sigma),1),round(float(halo),1)
def env(profile,sigma,halo,model=2):
    z={'HOST_OPTICAL_MODEL':str(model),'HOST_OPTICAL_SIGMA_MM':str(sigma),'HOST_OPTICAL_SURROUND':str(halo)}
    for port,vals in PROFILES[profile].items():
        for k,v in vals.items():z[f'HOST_SENSOR_{port}_{k.upper()}']=str(v)
    return z
def compile_app(app,work,profile):
    d=work/profile;d.mkdir()
    src=(app/'PID_Line_Tracer_V2_G_Field.c').read_text()
    vals=PROFILES[profile]
    for port,side in [('B','left'),('D','right')]:
        for c in ('white','black'):
            pat=rf'(\.{c}_{side}\s*=\s*)[\d.]+f'
            src,n=re.subn(pat,lambda m:m[1]+f'{vals[port][c]:.1f}f',src,count=1)
            assert n==1
    (d/'firmware.c').write_text(src)
    obj=d/'fw.o';exe=d/'host'
    subprocess.run(['cc','-O2','-std=c11','-Werror=implicit-function-declaration','-I',str(work),'-I',str(HOST),'-I',str(app),'-c',str(d/'firmware.c'),'-o',str(obj)],check=True)
    subprocess.run(['cc','-O2','-std=c11','-I',str(HOST),str(HOST/'host_spike_lr_optical.c'),str(obj),'-lm','-o',str(exe)],check=True)
    return exe
def main():
    p=argparse.ArgumentParser();p.add_argument('--app',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--workers',type=int,default=6)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True); out=a.output.resolve(); app=a.app.resolve()
    sigma,halo=fit();print('ILLUSTRATION SHAPE ONLY',sigma,halo,flush=True)
    offsets={'nominal':{},'lateral_m4':{'HOST_START_LATERAL_MM':'-4'},'lateral_p4':{'HOST_START_LATERAL_MM':'4'},'heading_m3':{'HOST_START_HEADING_DEG':'-3'},'heading_p3':{'HOST_START_HEADING_DEG':'3'}}
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);prepare_headers(w);harness.prepare_rasters(w)
        exes={k:compile_app(app,w,k) for k in PROFILES}
        # Exactly five columns of 4mm each, synthetic white/black plane.
        plane=w/'strip.ppm'
        image=np.full((719,1058,3),255,np.uint8);image[:,527:532]=0
        plane.write_bytes(b'P6\n1058 719\n255\n'+image.tobytes())
        sweep_out=out/'sensor_sweeps.csv'
        with sweep_out.open('w') as f:
            writer=None
            for prof in PROFILES:
                for variant,ss,hh,mod in [('gaussian',sigma,0,1),('illustration',sigma,halo,2),('old_box',sigma,0,0)]:
                    e={k:v for k,v in os.environ.items() if not k.startswith('HOST_')};e.update(env(prof,ss,hh,mod)); res=subprocess.check_output([str(exes[prof]),'--sensor-sweep',str(plane)],env=e,text=True)
                    sweep=list(csv.DictReader(res.splitlines()))
                    assert len(sweep)==141
                    for port in ('B','D'):
                        Key=port.lower()+'_reflectance'
                        vals=PROFILES[prof][port]
                        a0,center,a1=map(lambda row:float(row[Key]),(sweep[0],sweep[70],sweep[-1]))
                        assert abs(a0-vals['white'])<0.5 and abs(a1-vals['white'])<0.5
                        assert abs(center-vals['black'])<5
                        if mod != 0: # legacy nearest-pixel rounding is asymmetric at half-pixel ties
                            assert max(abs(float(l[Key])-float(r[Key])) for l,r in zip(sweep,reversed(sweep)))<0.11
                    for row in sweep:
                        row={'profile':prof,'model':variant,**row}
                        if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                        writer.writerow(row)
        tasks=[]
        for profile in PROFILES:
            for variant,cal in [('matched',profile),('fixed_default',DEFAULT)]:
                for label,offset in offsets.items():
                    for route in harness.WP:
                        tasks.append((variant,profile,route,label,cal,{**env(profile,sigma,halo),**offset}))
        for model,ss,hh,mod in [('old_box',sigma,0,0),('gaussian',sigma,0,1),('narrow',max(1,sigma-1),halo,2),('wide',sigma+1,halo,2)]:
            for label,offset in offsets.items():
                for route in harness.WP:
                    tasks.append((model,DEFAULT,route,label,DEFAULT,{**env(DEFAULT,ss,hh,mod),**offset}))
        # Identical default matched/fixed nominal data are kept for comparison.
        results=[]
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            futs={pool.submit(harness.run,exes[cal],'width20',route,f'{variant}_{profile}_{label}',e):(variant,profile,route,label,cal) for variant,profile,route,label,cal,e in tasks}
            for i,f in enumerate(as_completed(futs),1):
                variant,profile,route,label,cal=futs[f];z=f.result()
                results.append(dict(variant=variant,profile=profile,route=route,start=label,firmware_calibration=cal,**z))
                if i%20==0:print('PROGRESS',i,'/',len(tasks),flush=True)
        results.sort(key=lambda z:(z['variant'],z['profile'],z['route'],z['start']))
        (out/'results.json').write_text(json.dumps(dict(sigma_mm=sigma,surround=halo,profiles=PROFILES,results=results),indent=2))
        for variant in sorted(set(z['variant'] for z in results)):
            z=[z for z in results if z['variant']==variant]
            times=[s['time'] for s in z if s['ok']]
            print(variant,sum(s['ok'] for s in z),'/',len(z),'median seconds',round(statistics.median(times),2) if times else None,flush=True)
if __name__=='__main__':main()
