"""Model-based straight-stripe trajectories, independent continuous offset
positions and noisy samples. C observer exercised directly. No empirical
sensor/noise accuracy claim. No actual measured spatial response available.
"""
import argparse,ctypes,json,subprocess,tempfile,math
from pathlib import Path
import numpy as np
from test_calibrated_sensor_model import response
HOST=Path(__file__).resolve().parent
def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    results=[]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);(w/'wrap.c').write_text('''#include "route_temporal_observer.h"
#include "route_distance_observer_ensemble.h"
static route_temporal_t state[2];
void reset(void){route_temporal_reset(&state[0]);route_temporal_reset(&state[1]);}
void step(float b,float d,int right,float mm,float yaw,float dt,int ensemble,float *out){
    route_distance_observation_t o=route_distance_observe(b,d,right!=0);
    route_distance_observation_t h=ensemble?route_distance_observe_ensemble(b,d,right!=0):o;
    route_temporal_result_t r=route_temporal_update(&state[ensemble],true,h,right!=0,mm,yaw,dt);
    out[0]=o.valid;out[1]=o.center_mm;out[2]=r.valid;out[3]=r.center;out[4]=r.lo;out[5]=r.hi;
    out[6]=r.tracking;out[7]=r.restarted;
}
''')
        subprocess.run(['cc','-O2','-shared','-fPIC','-I',str(HOST),str(w/'wrap.c'),'-lm','-o',str(w/'wrap.so')],check=True)
        lib=ctypes.CDLL(str(w/'wrap.so'));lib.step.argtypes=[ctypes.c_float,ctypes.c_float,ctypes.c_int,ctypes.c_float,ctypes.c_float,ctypes.c_float,ctypes.c_int,ctypes.POINTER(ctypes.c_float)]
        lib.step.restype=None;lib.reset.restype=None
        rng=np.random.default_rng(2706)
        for sigma in (2.5,3.5,4.5):
            for noise in (0,2,5):
                stats=[dict(ticks=0,instant=0,tracking=0,valid=0,borrowed=0,borrowed_within3=0,borrowed_interval_contains=0,borrowed_abs=[]) for _ in range(2)]
                for trial in range(40):
                    side=1 if trial%2==0 else -1;right=side<0
                    initial=rng.uniform(-6,6);phase=rng.uniform(0,2*np.pi)
                    ds=rng.uniform(.7,2.0);distance=0;drift=rng.uniform(-.3,.3);scale=rng.uniform(.99,1.01)
                    x=side*(12+rng.uniform(-4,4));theta=initial;lib.reset()
                    for n in range(120):
                        next_theta=initial+3*math.sin(n*.035+phase)
                        x+=ds*math.sin(math.radians((theta+next_theta)/2))+35*(math.sin(math.radians(next_theta))-math.sin(math.radians(theta)))
                        theta=next_theta;distance+=ds
                        # lateral sensor spacing projects onto line normal
                        aoff=12*math.cos(math.radians(theta))
                        val=np.clip(100*(1-response([abs(x+aoff),abs(x-aoff)],sigma,.2))+rng.normal(0,noise,2),0,100)
                        for en,z in enumerate(stats):
                            arr=(ctypes.c_float*8)()
                            lib.step(*map(float,val),int(right),distance*scale,theta+drift*n*.01,.01,en,arr)
                            ins,xi,ok,xt,lo,hi,track,_=arr;z['ticks']+=1;z['instant']+=int(ins);z['tracking']+=int(track);z['valid']+=int(ok)
                            if ok and not ins:
                                z['borrowed']+=1;z['borrowed_within3']+=int(abs(xt-x)<=3);z['borrowed_interval_contains']+=int(lo<=x<=hi);z['borrowed_abs'].append(abs(xt-x))
                for en,z in enumerate(stats):
                    err=z.pop('borrowed_abs')
                    results.append(dict(optics_sigma_mm=sigma,noise_std=noise,temporal_model=('single','ensemble')[en],**z,
                        borrowed_mae_mm=round(float(np.mean(err)),3) if err else None))
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(results,indent=2)+'\n')
    for x in results:print(x)
if __name__=='__main__':main()
