"""Compare the host sampler with the analytical response of a straight stripe.

This checks numerical error only; the Gaussian/negative-surround PSF is still
a hypothesis. The 20 mm stripe is off-grid by 0.37 mm to exercise registration.
"""
import argparse,csv,io,math,os,subprocess,tempfile
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.special import erf
from run import compile_host

def main():
    p=argparse.ArgumentParser();p.add_argument('--app',type=Path,required=True);p.add_argument('--post',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    rows=[]
    with tempfile.TemporaryDirectory() as t:
        work=Path(t);exe=compile_host(a.app.resolve(),a.post.resolve(),work)
        for factor,area in [(1,False),(2,False),(4,False),(1,True),(2,True),(4,True)]:
            w=(1058-1)*factor+1;h=(719-1)*factor+1
            xx=(np.arange(w)/factor-529)*4
            im=np.full((h,w,3),255,np.uint8)
            if area:
                half=2/factor
                cov=np.clip((np.minimum(xx+half,.37+10)-np.maximum(xx-half,.37-10))/(2*half),0,1)
                im[:]=np.rint(255*(1-cov))[None,:,None].astype(np.uint8)
            else:im[:,np.abs(xx-.37)<10]=0
            path=work/f'stripe{factor}.ppm';Image.fromarray(im).save(path)
            env={k:v for k,v in os.environ.items() if not k.startswith('HOST_')}
            env.update(HOST_OPTICAL_MODEL='2',HOST_OPTICAL_FACTOR=str(factor),HOST_OPTICAL_SIGMA_MM='3.5',HOST_OPTICAL_SURROUND='.2')
            run=subprocess.run([str(exe),'--sensor-sweep',str(path)],env=env,capture_output=True,text=True,check=True,timeout=90)
            records=list(csv.DictReader(io.StringIO(run.stdout)))
            x=np.array([float(r['offset_mm']) for r in records]);sensor=np.array([float(r['b_r']) for r in records])
            # Integral of a normal density over an off-grid 20 mm stripe.
            def stripe(sigma):
                return .5*(erf((10-(x-.37))/(sigma*math.sqrt(2)))-erf((-10-(x-.37))/(sigma*math.sqrt(2))))
            dark=1.2*stripe(3.5)-.2*stripe(8.4)
            ideal=np.clip((82.4-(82.4-26.4)*dark)*10.24,0,1023)
            err=sensor-ideal
            rows.append(dict(surface="area" if area else "point",mm_per_px=4/factor,rmse_rgb=float(np.sqrt(np.mean(err**2))),max_abs_rgb=float(np.max(np.abs(err))),sample_count=len(x)))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    print(rows)
if __name__=='__main__':main()
