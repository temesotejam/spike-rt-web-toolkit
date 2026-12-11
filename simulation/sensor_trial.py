import math,csv,pathlib,random,json
MODEL=json.loads(pathlib.Path(__file__).with_name('measured_model.json').read_text())
TAU=MODEL['fit'][1]['tau']
from baseline import P,nearest,wrap,DT,TRACK
from sensor_controller import Controller
def run(speed,seed=None,stress=False):
    rng=random.Random(seed)
    noisy=seed is not None
    c=Controller(target=-12)
    x,y,h=0,12,0
    vl=vr=0.
    rows=[]
    done=False
    delay=[]
    tau=TAU*(rng.uniform(.8,1.3) if stress else 1)
    gain_l=rng.uniform(.92,1.04) if stress else 1
    gain_r=rng.uniform(.92,1.04) if stress else 1
    for k in range(20000):
        b,d=[max(0,min(100,(nearest(x+35*math.cos(h)-lat*math.sin(h),y+35*math.sin(h)+lat*math.cos(h))[0]-12)*10)) for lat in (20,-20)]
        if noisy:
            ambient=8*math.sin(k*DT*.7)
            b=max(0,min(100,b+ambient+rng.gauss(0,3)))
            d=max(0,min(100,d+ambient+rng.gauss(0,3)))
        l,r=c.step(b,d,(vr-vl)/TRACK+(rng.gauss(0,.02) if noisy else 0),(vl+vr)/2,DT,speed)
        if stress:
            # Assumed 20 ms command delay and wheel speed asymmetry.
            delay.append((l,r))
            l,r=delay.pop(0) if len(delay)>2 else (0.,0.)
            l*=gain_l;r*=gain_r
        vl+=(l-vl)*DT/tau;vr+=(r-vr)*DT/tau
        h=wrap(h+(vr-vl)/TRACK*DT)
        x+=(vl+vr)/2*math.cos(h)*DT;y+=(vl+vr)/2*math.sin(h)*DT
        dist,seg,_,_=nearest(x,y)
        if k%10==0:rows.append((k*DT,x,y,h,b,d,vl,vr,seg,dist,c.offset,c.lost))
        if seg==2 and math.hypot(x-P[-1][0],y-P[-1][1])<50:
            done=True;break
        if c.lost>3.5:break
    return rows,done
def main():
    out=pathlib.Path("simulation/output");out.mkdir(parents=True,exist_ok=True)
    for speed in (100,150,200,250,300):
        rows,done=run(speed)
        with (out/f"sensor_{speed}.csv").open("w") as f:
            w=csv.writer(f);w.writerow("t x y heading B D vl vr segment distance_to_line estimated_offset lost_seconds".split());w.writerows(rows)
        print("SENSOR",speed,done,round(rows[-1][0],2),round(max(r[9] for r in rows),2),rows[-1][8])
    for speed in (100,150,200,250,300):
        results=[run(speed,seed) for seed in range(10)]
        print("ROBUST",speed,sum(done for _,done in results),len(results),round(max(max(r[9] for r in rows) for rows,_ in results),2))
    for speed in (100,150,200,250,300):
        results=[run(speed,seed,True) for seed in range(10)]
        print("STRESS",speed,sum(done for _,done in results),len(results),round(max(max(r[9] for r in rows) for rows,_ in results),2))
        rows,done=max(results,key=lambda item:(not item[1],max(r[9] for r in item[0])))
        with (out/f"stress_{speed}.csv").open("w") as f:
            w=csv.writer(f);w.writerow("t x y heading B D vl vr segment distance_to_line estimated_offset lost_seconds".split());w.writerows(rows)
if __name__=="__main__":main()
