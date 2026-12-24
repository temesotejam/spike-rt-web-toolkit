from pathlib import Path
import sys, ctypes as C, json, math, statistics, random, subprocess, tempfile, argparse
from dataclasses import replace
parser=argparse.ArgumentParser(description='Standalone hardware-controller test with a synthetic IMU rate sensor')
parser.add_argument('--sim-dir',type=Path,required=True)
parser.add_argument('--source',type=Path,required=True)
parser.add_argument('--matrix',choices=['nominal','mild','stress'],default='mild')
parser.add_argument('--baseline',action='store_true',help='Original five-argument host entry point')
args=parser.parse_args()
sys.path.insert(0,str(args.sim_dir.resolve()))
from sim import Plant, Field, matrix
class Obs(C.Structure):
    _fields_=[("t",C.c_double),("enc",C.c_double),("yaw",C.c_double),("dark",C.c_double*2),("vl",C.c_double),("vr",C.c_double),("red",C.c_int*2),("colored",C.c_int*2),("sample_t",C.c_double*2),("sample_time_valid",C.c_bool)]
class Result(C.Structure):
    _fields_=[("x",C.c_int),("y",C.c_int),("retries",C.c_int),("time",C.c_double),("correction",C.c_double),("delta_ms",C.c_double),("reason",C.c_char_p)]
SAMPLE=C.CFUNCTYPE(C.c_int,C.c_double,C.c_double,C.POINTER(Obs))
STAGE=C.CFUNCTYPE(None,C.c_char_p,C.c_int,C.c_int,C.c_int)
RATE=C.CFUNCTYPE(C.c_double)
build=tempfile.TemporaryDirectory();so=Path(build.name)/'post_trace.so'
subprocess.run(['cc','-DPOST_TRACE_HOST','-shared','-fPIC','-std=c11','-O2','-Wall','-Wextra','-Werror',str(args.source),'-lm','-o',str(so)],check=True)
lib=C.CDLL(str(so))
lib.post_trace_run.argtypes=[C.c_int,C.c_double,SAMPLE,STAGE]+([] if args.baseline else [RATE,C.POINTER(C.c_double)])+[C.POINTER(Result)]
lib.post_trace_run.restype=C.c_int
def run(route,case,abort_at=None):
    case=replace(case,sensor_forward=55.)
    field=Field(route,55.);p=Plant(field,case)
    # Rate-sensor model (actual firmware reads angular velocity, not angle).
    # Physical truth is used only here to synthesize the noisy sensor sample.
    rng=random.Random(7777+case.seed)
    def read_rate():
        return case.gyro_drift+rng.gauss(0,.5 if case.gyro_noise else 0.)
    cal=[]
    for _ in range(125):
        prev=p.step(0,0);cal.append(read_rate())
    bias=C.c_double(statistics.mean(cal))
    yaw=math.pi/2;rate=0.;last_fused=None
    commands=[];stages=[]
    @SAMPLE
    def sample(v,w,out):
        nonlocal prev,yaw,rate,last_fused
        before=p.th; o=p.step(v,w);commands.append((p.t,v,w))
        if abort_at is not None and o.t>=abort_at:return 0
        dt=o.t-prev.t
        rate=math.degrees((p.th-before)/dt)+read_rate()
        gy=rate-bias.value; en=math.degrees((o.vr-o.vl)/144.)
        fused=.75*gy+.25*en if abs(gy-en)<8. else gy
        if max(abs(o.vl),abs(o.vr))<.35 and abs(gy)<5.:fused=0.
        yaw+=math.radians(gy if args.baseline else (fused if last_fused is None else .5*(last_fused+fused)))*dt
        last_fused=fused;prev=o
        row=Obs(o.t,o.enc,yaw,(C.c_double*2)(o.bl,o.br),o.vl,o.vr,
          (C.c_int*2)(o.red_l,o.red_r),(C.c_int*2)(o.col_l is not None,o.col_r is not None),(C.c_double*2)(o.t,o.t),True)
        if args.baseline:
            C.memmove(out,C.byref(row),Obs.sample_t.offset)
        else:
            out[0]=row
        return 1
    @RATE
    def gyro_rate():return rate
    @STAGE
    def stage(label,x,y,retry):
        p.phase=label.decode();p.counts=(x,y);stages.append((p.t,p.phase,x,y,retry))
    r=Result()
    complete=lib.post_trace_run(1 if route=='L' else -1,55.,sample,stage,*([] if args.baseline else [gyro_rate,C.byref(bias)]),C.byref(r))
    margin,dist=field.goal_result(p.x,p.y,p.th)
    return dict(route=route,case=case.name,complete=bool(complete),success=bool(complete and not p.outside and margin>=0 and r.x==4 and r.y==3),reason=r.reason.decode(),x=r.x,y=r.y,retries=r.retries,margin=margin,dist=dist,time=r.time,outside=p.outside,recalibrations=sum(z[1]=='gyro_recalibrated' for z in stages))
if __name__=='__main__':
    group=args.matrix
    rows=[run(r,c) for r in ('L','R') for c in matrix(group)]
    print(json.dumps(rows,ensure_ascii=False,indent=2))
    print('success',sum(r['success'] for r in rows),'/',len(rows),flush=True)
    abort=run('L',matrix('nominal')[0],abort_at=3)
    assert not abort['complete'] and abort['reason']=='sensor_or_user_stop',abort
    if group in ('nominal','mild') and not args.baseline: assert all(x['success'] for x in rows)
