from pathlib import Path
import sys, ctypes as C, json, statistics, subprocess, tempfile
from dataclasses import replace
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"simulation"/"post_line_trace"))
from sim import Plant, Field, matrix, rad
class Obs(C.Structure):
    _fields_=[("t",C.c_double),("enc",C.c_double),("yaw",C.c_double),
      ("dark",C.c_double*2),("vl",C.c_double),("vr",C.c_double),("red",C.c_int*2),("colored",C.c_int*2)]
class Result(C.Structure):
    _fields_=[("x",C.c_int),("y",C.c_int),("retries",C.c_int),
              ("time",C.c_double),("correction",C.c_double),("delta_ms",C.c_double),("reason",C.c_char_p)]
SAMPLE=C.CFUNCTYPE(C.c_int,C.c_double,C.c_double,C.POINTER(Obs))
STAGE=C.CFUNCTYPE(None,C.c_char_p,C.c_int,C.c_int,C.c_int)
build=tempfile.TemporaryDirectory()
so=Path(build.name)/'post_trace.so'
source=ROOT/'apps'/'assignments'/'Post_Line_Trace_LR'/'Post_Line_Trace_LR.c'
subprocess.run(['cc','-DPOST_TRACE_HOST','-shared','-fPIC','-std=c11','-O2','-Wall','-Wextra','-Werror',str(source),'-lm','-o',str(so)],check=True)
lib=C.CDLL(str(so))
lib.post_trace_run.argtypes=[C.c_int,C.c_double,SAMPLE,STAGE,C.POINTER(Result)]
lib.post_trace_run.restype=C.c_int
def run(route,case,abort_at=None):
    case=replace(case,sensor_forward=55.)
    field=Field(route,55.);p=Plant(field,case)
    # Match firmware static gyro calibration with the simulation observations.
    cal=[p.step(0,0) for _ in range(125)]
    mt=statistics.mean(o.t for o in cal);mg=statistics.mean(o.gyro for o in cal)
    drift=sum((o.t-mt)*(o.gyro-mg) for o in cal)/sum((o.t-mt)**2 for o in cal)
    @SAMPLE
    def sample(v,w,out):
        o=p.step(v,w)
        if abort_at is not None and o.t>=abort_at:return 0
        out[0]=Obs(o.t,o.enc,o.gyro-drift*o.t,(C.c_double*2)(o.bl,o.br),o.vl,o.vr,
          (C.c_int*2)(o.red_l,o.red_r),(C.c_int*2)(o.col_l is not None,o.col_r is not None))
        return 1
    @STAGE
    def stage(label,x,y,retry):
        p.phase=label.decode();p.counts=(x,y)
    r=Result()
    complete=lib.post_trace_run(1 if route=='L' else -1,55.,sample,stage,C.byref(r))
    margin,dist=field.goal_result(p.x,p.y,p.th)
    return dict(route=route,case=case.name,complete=bool(complete),success=bool(complete and not p.outside and margin>=0 and r.x==4 and r.y==3),reason=r.reason.decode(),x=r.x,y=r.y,retries=r.retries,margin=margin,dist=dist,time=r.time,outside=p.outside)
if __name__=='__main__':
    group=sys.argv[1] if len(sys.argv)>1 else 'nominal'
    rows=[run(r,c) for r in ('L','R') for c in matrix(group)]
    print(json.dumps(rows,ensure_ascii=False,indent=2))
    print('success',sum(r['success'] for r in rows),'/',len(rows),flush=True)
    if group in ('nominal','mild'): assert all(r['success'] for r in rows),[r for r in rows if not r['success']]
    abort=run('L',matrix('nominal')[0],abort_at=3)
    assert not abort['complete'] and abort['reason']=='sensor_or_user_stop',abort
