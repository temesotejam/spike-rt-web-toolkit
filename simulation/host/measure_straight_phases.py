"""Offline phase metrics on actual host traces; coordinates never enter firmware."""
import numpy as np,csv,json,re
from pathlib import Path
def phase_metrics(path):
 d=Path(path);m=json.loads((d/'ordered_route_firmware_summary.json').read_text());result={}
 for route in ('left_route','right_route'):
  log=(d/(route+'_firmware.log')).read_text()
  t0=int(re.search(r'ROUTE event_absolute_us=(\d+)',log)[1])-1000*int(re.search(r'ROUTE event_time_ms=(\d+)',log)[1])
  rows=list(csv.DictReader((d/(route+'_firmware_trace.csv')).open()))
  t=np.array([(float(r['time_us'])-t0)/1e6 for r in rows]);x=np.array([float(r['x_mm']) for r in rows]);y=np.array([float(r['y_mm']) for r in rows]);v=np.hypot(np.gradient(x,t),np.gradient(y,t))
  sx,sy=m[route]['start_origin_px'];xp=sx+x/4;yp=sy-y/4
  event8=next((int(e['time_us'])-t0)/1e6 for e in json.loads((d/(route+'_event_positions.json')).read_text()) if e['event']==8)
  # Fixed physical cuts within straight portions, excluding curves.
  axes=[('initial',yp,100,600,0,30),
        ('middle',xp if route=='right_route' else -xp,650 if route=='right_route' else -400,950 if route=='right_route' else -110,0,45),
        ('final',-yp,-600,-270,event8,t[-1])]
  out={}
  for label,z,a,b,lo,hi in axes:
   enter=np.flatnonzero((t>=lo)&(t<=hi)&(z>=a))
   assert len(enter),(route,label)
   i=int(enter[0])
   exit=np.flatnonzero((np.arange(len(t))>=i)&(t<=hi)&(z>=b))
   assert len(exit),(route,label)
   j=int(exit[0])
   def cross(k,p):
    if k==0:return t[k]
    return np.interp(p,[z[k-1],z[k]],[t[k-1],t[k]])
   start,end=cross(i,a),cross(j,b)
   out[label]={'length_mm':(b-a)*4,'time_s':round(end-start,3),'mean_mm_s':round((b-a)*4/(end-start),1),'max_mm_s':round(float(v[i:j+1].max()),1),'p95_mm_s':round(float(np.percentile(v[i:j+1],95)),1)}
  result[route]=out
 return result
if __name__=='__main__':
 import sys
 print(json.dumps(phase_metrics(sys.argv[1]),indent=2))
