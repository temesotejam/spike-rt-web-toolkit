"""Closed-loop L/R validation. Strict ordered route, physical-line envelope, six tones and red goal. Optical models are sensitivity tests, not fitted sensor characteristics."""
import sys,os,math,json,re,subprocess,csv,statistics,time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import numpy as np
import cv2
from PIL import Image
from check_route_imu import HOST,HOST_DEFAULTS
from check_route_field import validate_sound
from run_ordered_competition import load_route,reference_chassis_path
# This harness is meant for the competition L/R app checked out from main.
from check_route_imu import (ROOT, COURSE, WAYPOINTS, MATRICES, FRESH_HOLDOUT,
    NEW_HOLDOUT, LATE_HOLDOUT, STALL_RECHECK, ENTRY_HOLDOUT, prepare_headers)
from prepare_nominal_width_course import widen_black
import argparse, tempfile
ALL={}
RASTERS={}
WP={}
REF={}
DT={}
def prepare_rasters(work):
    global RASTERS,WP,REF,DT
    width20=work/'course_20mm.png'
    image,_=widen_black(np.asarray(Image.open(COURSE).convert('RGB')))
    Image.fromarray(image).save(width20)
    RASTERS={'original':(work/'original.ppm',COURSE),'width20':(work/'width20.ppm',width20)}
    for ppm,png in RASTERS.values():
        subprocess.run([sys.executable,str(HOST/'prepare_course.py'),str(png),str(ppm)],check=True)
    refs=work/'ordered_route'
    subprocess.run([sys.executable,str(HOST/'build_ordered_competition_route.py'),str(COURSE),str(WAYPOINTS),str(refs)],check=True)
    WP=json.loads(WAYPOINTS.read_text())['routes']
    REF={r:np.array(reference_chassis_path(load_route(refs/f'{r}_ordered_route.csv'))) for r in WP}
    for k,(ppm,png) in RASTERS.items():
        img=np.array(Image.open(png).convert('RGB'))
        mask=(img==[0,0,0]).all(2)|(img==[21,112,184]).all(2)
        DT[k]=cv2.distanceTransform((~mask).astype(np.uint8),cv2.DIST_L2,5)
def run(exe,raster,route,name,case):
 items=WP[route];start=items[0];goal=items[-1]
 sx,sy=start['point_px'];heading=float(start['heading_image_deg'])
 env={k:v for k,v in os.environ.items() if not k.startswith('HOST_')}
 env.update(HOST_DEFAULTS,HOST_FIELD_MODE='1',HOST_TEST_ROUTE=route,HOST_BOUNDARY_MODE='RIGHT' if route=='right_route' else 'LEFT')
 env.update(case)
 lateral=float(env['HOST_START_LATERAL_MM']);forward=float(env.get('HOST_START_FORWARD_MM','0'));a=math.radians(heading);sx+=(-math.sin(a)*lateral+math.cos(a)*forward)/4;sy+=(math.cos(a)*lateral+math.sin(a)*forward)/4
 heading+=float(env['HOST_START_HEADING_DEG'])
 args=[str(Path(exe).resolve()),'run','plant','long',str(Path(RASTERS[raster][0]).resolve()),str(sx),str(sy),str(heading),*map(str,goal['point_px']),str(goal.get('goal_radius_px',12.0)),str(goal.get('max_duration_s',100.0))]
 p=subprocess.run(args,env=env,capture_output=True,text=True,timeout=90)
 log=p.stderr
 tr=np.array([list(map(float,l.split(',')[1:])) for l in p.stdout.splitlines() if l.startswith('TRACE,')])
 events=[int(x) for x in re.findall(r'ROUTE event=(\d+)',log)]
 snd,cross=validate_sound(log)
 g=re.search(r'FIELD goal stop status=(\w+) travel_mmx10=(-?\d+) elapsed_ms=(\d+)',log)
 goal_ok=bool(g and g[1]=='RED_GOAL' and 250<=int(g[2])<=300 and int(g[3])<900)
 failure=re.search(r'ROUTE crossing failed;[^\n]*|ROUTE distance switch failed;[^\n]*|BOUNDARY recovery limit[^\n]*',log)
 if len(tr)==0: return dict(ok=False,events=events,sound=snd,reason='no trace')
 actual=np.stack([sx+tr[:,1]/4,sy-tr[:,2]/4],1)
 # Preserve original runner metric: use nearest forward point, 101-reference window.
 ref=REF[route];cursor=0;errs=[]
 for point in actual:
  d=((ref[cursor:cursor+101]-point)**2).sum(1);j=int(d.argmin());cursor+=j;errs.append(math.sqrt(d[j]))
 dt=DT[raster]
 xy=np.rint(actual).astype(int);mx=np.clip(xy[:,0],0,dt.shape[1]-1);my=np.clip(xy[:,1],0,dt.shape[0]-1)
 line=round(float(dt[my,mx].max()),3);ordered=round(max(errs),3)
 sensor=actual+np.stack([np.cos(tr[:,3]),-np.sin(tr[:,3])],1)*35/4
 markers=[x['point_px'] for x in items if 'number' in x];i=0;hits=0
 for m in markers:
  j=np.flatnonzero(((sensor[i:]-m)**2).sum(1)<=144)
  if not len(j): break
  i+=int(j[0])+1;hits+=1
 center=(np.array(markers[4])+markers[5])*.5
 r=np.linalg.norm(actual-center,axis=1);ix=np.flatnonzero((r>=35)&(r<=85))
 wind=0.
 for seg in np.split(ix,np.flatnonzero(np.diff(ix)>1)+1):
  if len(seg)<6:continue
  a=np.unwrap(np.arctan2(actual[seg,1]-center[1],actual[seg,0]-center[0]))
  wind=max(wind,abs(a[-1]-a[0])*180/math.pi)
 lap=wind/360
 ok=bool(p.returncode==0 and events==list(range(1,9)) and snd and cross==[1,2,5,6,7,8] and goal_ok and hits==9 and .75<=lap<=1.35 and 'HOST CHECKPOINT 1' in p.stdout and not failure and line<=6 and ordered<=12)
 # derive run-relative duration from firmware event clock, not selection delay.
 abs_t=re.search(r'ROUTE event_absolute_us=(\d+)',log);rel_t=re.search(r'ROUTE event_time_ms=(\d+)',log)
 t0=int(abs_t[1])-1000*int(rel_t[1]) if abs_t and rel_t else tr[0,0]
 observer=re.search(r'DIST observer eligible=(\d+) valid=(\d+) near=(\d+) applied=(\d+) boost=(\d+)',log)
 observation=dict(zip(('eligible','valid','near','applied','boost'),map(int,observer.groups()))) if observer else None
 temporal_log=re.search(r'TEMP observer tracking=(\d+) valid=(\d+) borrowed=(\d+) restart=(\d+) gyro=(\d+) heading=(\d+)',log)
 temporal=dict(zip(('tracking','valid','borrowed','restart','gyro','heading'),map(int,temporal_log.groups()))) if temporal_log else None
 idle=re.search(r'IDLE B=(\d+) D=(\d+)',log)
 initial_rgb=dict(B=int(idle[1]),D=int(idle[2])) if idle else None
 before_first=log.split('ROUTE event=1',1)[0]
 # Startup statistics relative to first route event, not a global count.
 startup=dict(idle=initial_rgb,pre_event1_recoveries=before_first.count('BOUNDARY recovery LS='))
 # First three seconds: orientation relative to intended initial course
 # tangent, not the misaligned initial pose. Coordinates are host truth,
 # used for evaluation only, never read by the controller.
 first=(tr[:,0]>=t0)&(tr[:,0]<=t0+3000000)
 if first.any():
    q=tr[first];xy0=actual[first]
    course_angle=math.radians(float(start['heading_image_deg']))
    yaw_error=(np.degrees(-q[:,3])-math.degrees(course_angle)+180)%360-180
    # trace yaw is mathematical (y up); raster heading is y down.
    perpendicular=np.array([-math.sin(course_angle),math.cos(course_angle)])
    along=np.array([math.cos(course_angle),math.sin(course_angle)])
    delta=(xy0-np.array(start['point_px']))*4
    cross_mm=delta@perpendicular
    desired=16.0 if route=='right_route' else -12.0
    startup.update(max_heading_deg=round(float(np.abs(yaw_error).max()),2),
        max_lateral_error_mm=round(float(np.abs(cross_mm-desired).max()),2),
        first_marker_min_mm=round(float(np.min(np.linalg.norm(sensor[first]-np.array(markers[0]),axis=1))*4),2),
        end_lateral_error_mm=round(float(cross_mm[-1]-desired),2),
        lateral_span_mm=round(float(np.ptp(cross_mm)),2),
        forward_travel_mm=round(float((xy0[-1]-xy0[0])@along*4),2),
        max_line_edge_distance_mm=round(float(dt[my[first],mx[first]].max()*4),2))
 
 odom=re.search(r'HOST ODOM true_mm=([-\d.]+) encoder_mm=([-\d.]+) true_yaw=([-\d.]+) encoder_yaw=([-\d.]+)',p.stdout)
 truth=None
 if odom:
    true_mm,enc_mm,true_yaw,enc_yaw=map(float,odom.groups())
    truth=dict(true_mm=true_mm,encoder_mm=enc_mm,travel_error_mm=round(enc_mm-true_mm,3),
        true_yaw_deg=true_yaw,encoder_yaw_deg=enc_yaw,yaw_error_deg=round(enc_yaw-true_yaw,3))
 # Evaluation-only physical chassis speeds from true simulated XY samples.
 # Motor commands and wheel-rate estimates need not equal speed during slip.
 # Label intervals by observed path curvature, not by odometry.
 q=tr[tr[:,0]>=t0]
 speed_profile=None
 if len(q)>1:
    seconds=np.diff(q[:,0])*1e-6
    delta=np.diff(q[:,1:3],axis=0)
    headings=(q[1:,3]+q[:-1,3])/2
    v=(delta[:,0]*np.cos(headings)+delta[:,1]*np.sin(headings))/seconds
    w=np.abs(np.diff(np.unwrap(q[:,3])))/seconds
    curve=1000*w/np.maximum(np.abs(v),1)
    def speed_stats(mask):
       vals=v[mask]
       return dict(samples=int(len(vals)),median_mm_s=round(float(np.median(vals)),1),
          p95_mm_s=round(float(np.percentile(vals,95)),1),max_mm_s=round(float(np.max(vals)),1)) if len(vals) else None
    forward=v>5
    speed_profile=dict(forward=speed_stats(forward),straight=speed_stats(forward&(curve<.6)),
        curves=speed_stats(forward&(curve>=2)),distance_mm=round(float(np.sum(np.linalg.norm(delta,axis=1))),1),
        fast_seconds=round(float(seconds[v>=200].sum()),2))
 return dict(speed_profile=speed_profile,odometry_truth=truth,startup=startup,observer=observation,temporal=temporal,ok=ok,events=events,sound=snd,goal=goal_ok,time=round((tr[-1,0]-t0)/1e6,3),line=line,ordered=ordered,hits=hits,lap=round(lap,3),reason=failure[0] if failure else '',max_motor=float(np.abs(tr[:,4:6]).max()),progress=round(cursor/max(1,len(ref)-1),3))
def go(cfg,out,cases,workers=8):
 routes=list(WP);rasters=list(RASTERS)
 results={k:{r:{s:{} for s in routes} for r in rasters} for k in cfg}
 tasks=[(k,r,s,n,ALL[n]) for k in cfg for r in rasters for s in routes for n in cases]
 ts=time.monotonic()
 with ThreadPoolExecutor(max_workers=workers) as pool:
  futs={pool.submit(run,cfg[k],r,s,n,case):(k,r,s,n) for k,r,s,n,case in tasks}
  for i,f in enumerate(as_completed(futs),1):
   k,r,s,n=futs[f];v=f.result();results[k][r][s][n]=v
   if i%100==0:print('PROGRESS',i,'/',len(tasks),round(time.monotonic()-ts,1),flush=True)
 json.dump(dict(results=results,cases=cases),open(out,'w'),indent=2)
 for k,v in results.items():
  for r,w in v.items():
   for s,z in w.items():
    t=[x['time'] for x in z.values() if x['ok']]
    fail=[n for n,x in z.items() if not x['ok']]
    print('SUMMARY',k,r,s,len(t),len(z),round(statistics.median(t),2) if t else None,'nominal',z.get('nominal',{}).get('time'), 'fail',','.join(fail),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description="Validate L/R competition firmware with box and optical host sensors")
    p.add_argument('--app',type=Path,required=True,help="main checkout apps/assignments/PID_Line_Tracer_V2_G_Field")
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--matrix',choices=['all','optical','nominal'],default='optical')
    p.add_argument('--workers',type=int,default=8)
    p.add_argument('--extra-cases',type=Path,help="Additional JSON {case_name: HOST_* overrides}; replaces matrix")
    a=p.parse_args()
    for matrix in (*MATRICES.values(),FRESH_HOLDOUT,NEW_HOLDOUT,LATE_HOLDOUT,STALL_RECHECK,
                   ENTRY_HOLDOUT,json.loads((HOST/'route_visibility_holdout.json').read_text())):
        for n,d in matrix.items():
            if n in ALL: assert ALL[n]==d
            ALL[n]=d
    cases=list(ALL)
    if a.matrix=='nominal': cases=['nominal']
    if a.matrix=='optical':
        cases=[]
        for model,sigma,halo in [(1,2.5,0),(1,3.5,0),(1,4.5,0),(2,3.5,.25)]:
            for n in ['nominal','lateral_m4','lateral_p4','heading_m3','heading_p3']:
                key=f'opt{model}_s{sigma}_h{halo}_{n}'
                ALL[key]=dict(ALL[n],HOST_OPTICAL_MODEL=str(model),HOST_OPTICAL_SIGMA_MM=str(sigma),HOST_OPTICAL_SURROUND=str(halo))
                cases.append(key)
    if a.extra_cases:
        extra=json.loads(a.extra_cases.read_text()); ALL.update(extra); cases=list(extra)
    with tempfile.TemporaryDirectory() as t:
        work=Path(t); prepare_rasters(work);prepare_headers(work)
        app=a.app.resolve()
        obj,exe=work/'firmware.o',work/'host'
        subprocess.run(['cc','-O2','-std=c11','-Werror=implicit-function-declaration','-I',str(work),'-I',str(HOST),'-I',str(app),
                        '-c',str(app/'PID_Line_Tracer_V2_G_Field.c'),'-o',str(obj)],check=True)
        subprocess.run(['cc','-O2','-std=c11','-I',str(HOST),str(HOST/'host_spike_lr_optical.c'),str(obj),'-lm','-o',str(exe)],check=True)
        a.output.parent.mkdir(parents=True,exist_ok=True)
        go({'candidate':str(exe)},str(a.output),cases,a.workers)
