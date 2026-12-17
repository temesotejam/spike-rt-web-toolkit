"""Synthetic sweep of actual C estimator under independent positions and
assumed reflection noise; not a real sensor accuracy claim."""
import argparse,ctypes,json,subprocess,tempfile
from pathlib import Path
import numpy as np
from test_calibrated_sensor_model import response
HOST=Path(__file__).resolve().parent
def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    out=[]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td)
        (w/'wrap.c').write_text('''#include "route_distance_observer_ensemble.h"
void observe(float b,float d,int side,int model,float *out){
    route_distance_observation_t o=model?route_distance_observe_ensemble(b,d,side!=0):route_distance_observe(b,d,side!=0);
    out[0]=o.center_mm;out[1]=o.lower_mm;out[2]=o.upper_mm;out[3]=o.residual;out[4]=o.valid;out[5]=o.near_edge;
}
''')
        subprocess.run(['cc','-O2','-shared','-fPIC','-I',str(HOST),str(w/'wrap.c'),'-lm','-o',str(w/'wrap.so')],check=True)
        lib=ctypes.CDLL(str(w/'wrap.so'));lib.observe.argtypes=[ctypes.c_float,ctypes.c_float,ctypes.c_int,ctypes.c_int,ctypes.POINTER(ctypes.c_float)]
        lib.observe.restype=None
        rng=np.random.default_rng(6301)
        for sig in [2.5,3.5,4.5]:
            for noise in [0,2,5]:
                stats=[dict(valid=0,interval_contains=0,near=0,false_near=0,errors=[]) for _ in range(2)]
                total=0
                for x in np.arange(-34,34.001,.25):
                    for _ in range(4):
                        vals=np.clip(100*(1-response([abs(x+12),abs(x-12)],sig,.2))+rng.normal(0,noise,2),0,100)
                        total+=1
                        for m,z in enumerate(stats):
                            arr=(ctypes.c_float*6)()
                            lib.observe(*map(float,vals),int(x<0),m,arr)
                            v,lo,hi,_,ok,nr=arr
                            if ok:z['valid']+=1;z['interval_contains']+=int(lo<=x<=hi);z['errors'].append(abs(v-x))
                            if nr:z['near']+=1;z['false_near']+=int(abs(x-(-12 if x<0 else 12))>8)
                for i,z in enumerate(stats):
                    errors=z.pop('errors')
                    out.append(dict(model=('single','ensemble')[i],sigma_mm=sig,noise_std= noise,samples=total,**z,
                                    mae_mm=round(float(np.mean(errors)),3) if errors else None))
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(out,indent=2)+'\n')
    for z in out:print(z)
if __name__=='__main__':main()
