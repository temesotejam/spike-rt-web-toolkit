#!/usr/bin/env python3
"""Idealized ON/OFF RGB pair error decomposition; not a calibrated 45605 model."""
import argparse,csv,json,math
from pathlib import Path
CH=("R","G","B"); WHITE=(820.,820.,820.); BLACK=(90.,90.,90.); BASE=(80.,80.,80.); AMP=(35.,35.,35.)
def surface(kind,x,edge=0.,width=1.5):
    if kind=="white": return WHITE
    if kind=="black": return BLACK
    q=1/(1+math.exp(max(-60,min(60,(x-edge)/width))))
    return tuple(BLACK[i]+(WHITE[i]-BLACK[i])*q for i in range(3))
def ambient(t,f,phase):
    z=math.sin(2*math.pi*f*t+phase) if f else 0.
    return tuple(BASE[i]+AMP[i]*z for i in range(3))
def rms(v): return math.sqrt(sum(x*x for x in v)/len(v)) if v else 0.
def main():
    p=argparse.ArgumentParser();p.add_argument("--output",default="out/error-decomposition");p.add_argument("--speeds",nargs="+",type=float,default=[40,55,70]);p.add_argument("--frequencies",nargs="+",type=float,default=[0,50,60,100,120]);p.add_argument("--dt-ms",type=float,default=10);p.add_argument("--phases",type=int,default=72);p.add_argument("--edge-positions",nargs="+",type=float,default=[-5,-3,-1,0,1,3,5]);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True);dt=a.dt_ms/1000;rows=[]
    for v in a.speeds:
      for f in a.frequencies:
       for kind in ("white","black","boundary"):
        for x0 in ([0.] if kind!="boundary" else a.edge_positions):
         vals={k:[] for k in ("spatial","ambient","total")}
         for j in range(a.phases):
          ph=2*math.pi*j/a.phases;s0=surface(kind,x0);s1=surface(kind,x0+v*dt)
          a0=ambient(0,f,ph);a1=ambient(dt,f,ph)
          diffs={"spatial":[s0[i]-s1[i] for i in range(3)],"ambient":[a0[i]-a1[i] for i in range(3)]}
          diffs["total"]=[diffs["spatial"][i]+diffs["ambient"][i] for i in range(3)]
          for k in vals: vals[k].extend(diffs[k])
         for k,z in vals.items(): rows.append({"speed_mm_s":v,"pair_interval_ms":a.dt_ms,"flicker_hz":f,"surface":kind,"start_x_mm":x0,"metric":k,"rms_rgb":rms(z),"mae_rgb":sum(abs(x) for x in z)/len(z),"max_abs_rgb":max(map(abs,z))})
    with (out/"error_decomposition.csv").open("w",newline="") as f:
      w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    meta={"model":"idealized illustrative model; not measured/calibrated 45605","rows":len(rows),"dt_ms":a.dt_ms,"phases":a.phases,"assumptions":{"white":WHITE,"black":BLACK,"ambient_base":BASE,"ambient_amplitude":AMP,"boundary_width_mm":1.5}}
    (out/"summary.json").write_text(json.dumps(meta,indent=2));print(json.dumps(meta,indent=2))
if __name__=="__main__":main()
