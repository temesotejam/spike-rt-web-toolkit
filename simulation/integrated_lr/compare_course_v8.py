"""Compare actual encoder/gyro angle against a fixed ordered course reference.
No pose or fitted course information is provided to the running controller.
Input raw logs remain local. Common scale fitted only from known complete L
total distance; report nominal unscaled comparison as well. No per-source yaw,
translation or scale fit."""
import io, json, argparse
from pathlib import Path
import numpy as np, pandas as pd
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def load(p):
    lines=Path(p).read_text(encoding="utf-8",errors="replace").splitlines()
    h=next(l for l in lines if l.startswith("elapsed_ms,raw_left,"))
    n=len(h.split(","))
    rows=[l for l in lines if len(l.split(","))==n and l.split(",")[0].isdigit()
          and all(v.lstrip("-").isdigit() for v in l.split(","))]
    return pd.read_csv(io.StringIO(h+"\n"+"\n".join(rows)))
def reconstruct(d,heading,scale,fwd=80):
    # Use common signed travel from wheel counts, not odom_x/y (which already
    # depend on encoder yaw). Normalize both heading streams at run start.
    count=(d.left_count_deg.to_numpy()+d.right_count_deg.to_numpy())*.5
    ds=np.diff(count,prepend=count[0])*np.pi*88/360*scale
    h=np.unwrap(np.deg2rad(heading/10));h-=h[0]
    mid=(h+np.r_[h[0],h[:-1]])*.5
    x=np.cumsum(ds*np.sin(mid))+fwd*np.sin(h)
    y=np.cumsum(ds*np.cos(mid))+fwd*(np.cos(h)-1)
    return np.column_stack([x,y]),h
def metrics(x,ref,s,d,scale):
    dist,idx=cKDTree(ref).query(x)
    # Ordered arclength association: minimize geometric error with a
    # broad +/- 1.2m window about common traveled distance. Helps distinguish
    # repeated/junction arms; not a precision localization metric.
    progress=np.r_[0,np.cumsum(np.diff((d.left_count_deg.to_numpy()+d.right_count_deg.to_numpy())*.5)*np.pi*88/360*scale)]
    err=[]
    for p,v in zip(x,progress):
        a=np.searchsorted(s,max(0,v-1200));b=np.searchsorted(s,min(s[-1],v+1200),side="right")
        err.append(np.linalg.norm(ref[a:b]-p,axis=1).min() if a<b else np.linalg.norm(p-ref[-1]))
    return dict(nearest_mean_mm=float(np.mean(dist)),nearest_median_mm=float(np.median(dist)),
      nearest_p95_mm=float(np.quantile(dist,.95)),ordered_mean_mm=float(np.mean(err)),
      ordered_p95_mm=float(np.quantile(err,.95)),last_reference_distance_mm=float(s[idx[-1]]),
      end_to_goal_mm=float(np.linalg.norm(x[-1]-ref[-1])))
def main():
    a=argparse.ArgumentParser();a.add_argument("--reference",required=True);a.add_argument("--complete",required=True)
    a.add_argument("--partial",required=True);a.add_argument("--out",required=True);a.add_argument("--plot",required=True)
    o=a.parse_args()
    rr=pd.read_csv(o.reference);r=rr[["x_px","y_px"]].to_numpy()*4;r-=r[0]
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(r,axis=0),axis=1))]
    full=load(o.complete);part=load(o.partial)
    traveled=(full.left_count_deg.iloc[-1]-full.left_count_deg.iloc[0]+full.right_count_deg.iloc[-1]-full.right_count_deg.iloc[0])/2*np.pi*88/360
    common=s[-1]/traveled
    results={"reference_length_mm":float(s[-1]),"complete_encoder_travel_mm":float(traveled),"common_scale":float(common),"runs":{}}
    fig,axs=plt.subplots(2,2,figsize=(13,10),constrained_layout=True)
    for k,(tag,d) in enumerate([("completed",full),("partial",part)]):
        results["runs"][tag]={}
        for j,(scale_name,scale) in enumerate([("nominal",1.),("shared_length_scale",common)]):
            ax=axs[k,j];ax.plot(r[:,0]/1000,r[:,1]/1000,c="0.55",lw=3,label="Course centerline")
            data={}
            for label,key,color in [("Wheel encoder","odom_heading_x10","#1469b8"),("Gyro","imu_yaw_x10","#bf384b")]:
                x,h=reconstruct(d,d[key].to_numpy(),scale)
                ax.plot(x[:,0]/1000,x[:,1]/1000,c=color,lw=1.5,label=label)
                ax.scatter(x[-1,0]/1000,x[-1,1]/1000,c=color,s=45)
                data[label]=metrics(x,r,s,d,scale)
            results["runs"][tag][scale_name]=data
            ax.scatter(0,0,s=60,c="#252525",marker="^",label="Common start")
            ax.set_title(("Completed L (129.6 s)" if tag=="completed" else "Partial L (39.3 s)")+" | "+("nominal distance" if j==0 else f"shared scale {common:.3f}"))
            ax.set_aspect("equal");ax.invert_yaxis();ax.set_xlabel("Image x (m)");ax.set_ylabel("Image y (m)");ax.grid(alpha=.2);ax.legend(fontsize=8,loc="best")
        # Heading of known physical straight sections, robust median +/- RMS of median.
        segs={"first_straight":(3,18)}
        if tag=="completed":segs.update(mid_straight=(33,40),final_straight=(117,126))
        else:segs.update(mid_straight=(33,39.3))
        heads={}
        for name,(a,b) in segs.items():
            mask=(d.elapsed_ms>=1000*a)&(d.elapsed_ms<=1000*b)&(d.recovery==0)&(d.line_state.isin([1,2]))
            # Median heading on observed edge, not comparing to an exact measured yaw.
            exp={"first_straight":0,"mid_straight":-90,"final_straight":-180}[name]
            z={}
            for label,key in [("Wheel encoder","odom_heading_x10"),("Gyro","imu_yaw_x10")]:
                h=np.rad2deg(np.unwrap(np.deg2rad(d[key]/10)));diff=(h[mask]-exp+180)%360-180
                z[label]={"median_deg":float(exp+np.median(diff)),"median_abs_error_deg":float(np.median(abs(diff))),"p90_abs_error_deg":float(np.quantile(abs(diff),.9))}
            heads[name]={"expected_relative_deg":exp,"samples":int(mask.sum()),"data":z}
        results["runs"][tag]["straight_heading"]=heads
    fig.suptitle("Same measured wheel travel, different heading source\nFixed start and 80 mm sensor mounting; shared scale is diagnostic only",fontsize=15)
    fig.savefig(o.plot,dpi=160)
    Path(o.out).write_text(json.dumps(results,indent=2))
    print(json.dumps(results,indent=2))
if __name__=="__main__":main()
