"""Provisional closed-loop differential drive simulation; not hardware validated."""
import math, csv, pathlib
DT=.01
TRACK=144
WHEEL=88
# Approximate outer route, right turns, dimensions inferred from prior runs.
P=[(0,0),(3000,0),(3000,-2100),(1000,-2100)]
def nearest(x,y):
    best=None
    for i,((ax,ay),(bx,by)) in enumerate(zip(P,P[1:])):
        dx,dy=bx-ax,by-ay
        t=max(0,min(1,((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy)))
        qx,qy=ax+t*dx,ay+t*dy
        d=math.hypot(x-qx,y-qy)
        if best is None or d<best[0]: best=(d,i,qx,qy)
    return best
def wrap(a): return math.atan2(math.sin(a),math.cos(a))
def run(speed):
    x,y,h=0,0,0
    vl=vr=0
    rows=[]
    # Oracle path reference baseline, not yet a sensor-based controller.
    segment=0
    for k in range(20000):
        ax,ay=P[segment]; bx,by=P[segment+1]
        dx,dy=bx-ax,by-ay
        length=math.hypot(dx,dy)
        along=((x-ax)*dx+(y-ay)*dy)/length
        if along>=length-40 and segment<2:
            segment+=1
            ax,ay=P[segment]; bx,by=P[segment+1]
            dx,dy=bx-ax,by-ay; length=math.hypot(dx,dy)
            along=((x-ax)*dx+(y-ay)*dy)/length
        if segment==2 and along>=length-30: break
        cross=((x-ax)*(-dy)+(y-ay)*dx)/length
        desired=math.atan2(dy,dx)-math.atan2(cross,100)
        err=wrap(desired-h)
        v=speed*max(.15,math.cos(err)**2)
        omega=max(-3,min(3,4*err))
        l=v-omega*TRACK/2; r=v+omega*TRACK/2
        # provisional motor time constant
        vl+=(l-vl)*DT/.08; vr+=(r-vr)*DT/.08
        h=wrap(h+(vr-vl)/TRACK*DT)
        x+=(vl+vr)/2*math.cos(h)*DT; y+=(vl+vr)/2*math.sin(h)*DT
        sensors=[]
        for lateral in (20,-20):
            sx=x+35*math.cos(h)-lateral*math.sin(h)
            sy=y+35*math.sin(h)+lateral*math.cos(h)
            d=nearest(sx,sy)[0]
            sensors.append(max(0,min(100,(d-12)*100/10)))
        if k%10==0: rows.append((k*DT,x,y,h,*sensors,vl,vr,segment,nearest(x,y)[0]))
    return rows,segment==2 and along>=length-30
def main():
    out=pathlib.Path("simulation/output");out.mkdir(parents=True,exist_ok=True)
    for speed in (100,150,200,250,300):
        rows,done=run(speed)
        with (out/f"run_{speed}.csv").open("w") as f:
            w=csv.writer(f);w.writerow("t x y heading B D vl vr segment distance_to_line".split());w.writerows(rows)
        print(speed,done,round(rows[-1][0],2),round(max(r[-1] for r in rows),2))
if __name__=="__main__": main()
