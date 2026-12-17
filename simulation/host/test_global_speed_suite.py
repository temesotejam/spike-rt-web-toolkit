"""Reuse compiled firmware across the six existing strict L/R matrices.
All inputs are reproducible and previously published test generators; no
changes to the strict checker, geometry, or firmware model.
"""
import argparse,json,statistics,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import test_global_speed as g

d=g.previous.d
base=g.base
h=d.harness
sens=d.sens

def fresh():
    # Same generator as test_lr_speed_stability.py --fresh.
    for i,p in enumerate(sens.PROFILES):
        for j,(lat,heading,forward) in enumerate([(-6,4,-4),(6,-4,0),(-3,-2,0),(3,2,-3)]):
            k=(i+j)%4
            off=(1.5,-2.5,3.0,-1.0)[j];gain=(-.025,.035,.015,-.045)[j]
            wl,wr=((.9955,1.0045),(1.0045,.9955),(.99,1.01),(1.01,.99))[k]
            e={**d.light(off,gain,(.4,-.5,.6,-.4)[j],(.4,-.4,0,.5)[j],1,.7,
                         t=11+5*j,duration=78+3*j,ramp=1.1+.2*i,seed=1493+19*i+j),
               **d.wheel(wl,wr,(1,1,.99,1.01)[k],(.15,-.15,.3,-.3)[k]),
               'HOST_SENSOR_CENTER_SPACING_MM':str((23,24,25)[(i+j)%3]),
               'HOST_SENSOR_FORWARD_MM':str((33,35,37)[(i+2*j)%3]),
               'HOST_OPTICAL_SIGMA_MM':str((3.1,3.5,4.0)[(i+j)%3]),
               'HOST_MOTOR_TAU':str((.101,.111,.121)[(i+2*j)%3])}
            yield f'fresh_combo{i}_{j}',float(lat),float(heading),float(forward),p,e

def unseen():
    # Predeclared before selecting a combined candidate. Subtle light
    # changes, offset, motor/sensor geometry, wheel scale and gyro drift
    # vary jointly but within the same provisional engineering envelope.
    for i,p in enumerate(sens.PROFILES):
        for j,(lat,heading,forward) in enumerate([(-5,-3,-2),(5,3,-6),(-2,4,-3),(2,-4,-1)]):
            k=(2*i+j)%4
            wl,wr=((.997,1.003),(1.003,.997),(.9925,1.0075),(1.0075,.9925))[k]
            e={**d.light((-1.5,2.5,-2,3)[j],(.03,-.025,.04,-.035)[j],
                         (.6,-.4,.4,-.6)[j],(-.5,.5,-.5,.5)[j],1,.6,
                         t=15+6*j,duration=74+4*j,ramp=1.2+.15*i,seed=2609+23*i+j),
               **d.wheel(wl,wr,(.995,1.005,1,1)[k],(.2,-.2,.3,-.3)[k]),
               'HOST_SENSOR_CENTER_SPACING_MM':str((23,24,25)[(i+2*j)%3]),
               'HOST_SENSOR_FORWARD_MM':str((34,35,36)[(2*i+j)%3]),
               'HOST_OPTICAL_SIGMA_MM':str((3.0,3.6,4.1)[(i+j)%3]),
               'HOST_MOTOR_TAU':str((.104,.114,.124)[(i+2*j)%3])}
            yield f'unseen{i}_{j}',lat,heading,forward,p,e

def scenarios():
    for group in ('measured_envelope','subtle','nominal'):
        rows=d.case_list('tune' if group=='nominal' else group)
        for label,p,e in rows:
            if group=='nominal' and label!='nominal':continue
            for route in ('left_route','right_route'):
                center=28 if route=='right_route' else 0
                yield group,route,label,p,{**sens.env(p,3.5,.2),'HOST_START_LATERAL_MM':str(center),**e}
    for group,test in (('mixed',d.start.cases('mixed_verify')),('start',d.start.cases('holdout')),('fresh',fresh()),('unseen',unseen())):
        for label,lat,heading,fwd,p,e in test:
            for route in ('left_route','right_route'):
                if group=='start' and route!='right_route':continue
                center=28 if route=='right_route' else 0
                yield group,route,label,p,{**sens.env(p,3.5,.2),**e,'HOST_START_LATERAL_MM':str(center+lat),
                        'HOST_START_HEADING_DEG':str(heading),'HOST_START_FORWARD_MM':str(fwd)}
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--app',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--configs',nargs='+',default=['global_lr_balanced'])
    ap.add_argument('--groups',nargs='+',default=['nominal','measured_envelope','subtle','mixed','start','fresh'])
    ap.add_argument('--routes',nargs='+',default=['left_route','right_route'])
    ap.add_argument('--workers',type=int,default=8)
    a=ap.parse_args()
    tests=[x for x in scenarios() if x[0] in a.groups and x[1] in a.routes]
    rows=[]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);d.prepare_headers(w);h.prepare_rasters(w)
        exes={(c,p):base.compile_app(a.app.resolve(),w,c,p) for c in a.configs for p in sorted({x[3] for x in tests})}
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            jobs={pool.submit(h.run,exes[c,p],'width20',route,label,e):(c,group,route,label,p,e)
                  for c in a.configs for group,route,label,p,e in tests}
            for i,job in enumerate(as_completed(jobs),1):
                c,group,route,label,p,e=jobs[job]
                rows.append(dict(config=c,group=group,route=route,label=label,profile=p,environment=e,**job.result()))
                if i%20==0:print('PROGRESS',i,len(jobs),flush=True)
    rows.sort(key=lambda x:(x['config'],x['group'],x['route'],x['label']))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(dict(results=rows),indent=2))
    for c in a.configs:
        for group in a.groups:
            for route in a.routes:
                v=[x for x in rows if (x['config'],x['group'],x['route'])==(c,group,route)]
                if not v:continue
                ok=[x for x in v if x['ok']]
                print(c,group,route,len(ok),len(v),'median',statistics.median(x['time'] for x in ok) if ok else None,
                      'failures',[(x['label'],x['events'],x['hits'],x['reason']) for x in v if not x['ok']],flush=True)
if __name__=='__main__':main()
