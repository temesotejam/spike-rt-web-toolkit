"""Analyze historical SPIKE text exports. No external ground truth: compare
encoder heading and integrated gyro, and recompute endpoint from same wheel
increments with gyro heading. Do not infer absolute localization accuracy.
"""
import argparse,csv,hashlib,json,math
from pathlib import Path
import numpy as np

def extract(path):
    rows=[];header=None
    for line in path.read_text(errors='replace').splitlines():
        if line.startswith('elapsed_ms,'):
            header=line.split(',');rows=[]
        elif header and line.startswith('DATA_END'):
            if rows:yield header,rows
            header=None;rows=[]
        elif header:
            parts=line.split(',')
            if len(parts)==len(header):
                try:rows.append([float(x) for x in parts])
                except ValueError:pass
    if header and rows:yield header,rows

def stats(header,rows):
    a=np.array(rows);col=lambda k:a[:,header.index(k)]
    # Both sources have their own biases. Align only the initial angle.
    t=col('elapsed_ms')/1000
    enc=np.unwrap(np.deg2rad(col('odom_heading_x10')/10));imu=np.unwrap(np.deg2rad(col('imu_yaw_x10')/10))
    enc-=enc[0];imu-=imu[0]
    s=col('odom_distance_mm')-col('odom_distance_mm')[0]
    ds=np.diff(s);de=np.diff(enc);dg=np.diff(imu)
    err=np.rad2deg(enc-imu)
    # Same measured distance, heading-source substitutions only.
    ep=np.cumsum(ds[:,None]*np.stack([np.cos((enc[1:]+enc[:-1])*.5),np.sin((enc[1:]+enc[:-1])*.5)],1),axis=0)
    gp=np.cumsum(ds[:,None]*np.stack([np.cos((imu[1:]+imu[:-1])*.5),np.sin((imu[1:]+imu[:-1])*.5)],1),axis=0)
    gap=np.linalg.norm(ep-gp,axis=1)
    valid=col('imu_valid')>0;bias=col('imu_bias_valid')>0
    # Approximate yaw mismatch per metre of forward travel; not a fitted
    # wheel scale, since track width, gyro bias and recoveries also contribute.
    return dict(samples=len(t),duration_s=round(float(t[-1]-t[0]),2),net_distance_mm=round(float(s[-1]),1),
                imu_valid_pct=round(float(np.mean(valid&bias)*100),2),
                encoder_final_deg=round(float(np.rad2deg(enc[-1])),2),gyro_final_deg=round(float(np.rad2deg(imu[-1])),2),
                yaw_disagreement_final_deg=round(float(err[-1]),2),yaw_disagreement_max_deg=round(float(np.max(np.abs(err))),2),
                yaw_disagreement_p95_deg=round(float(np.quantile(np.abs(err),.95)),2),
                endpoint_heading_source_gap_mm=round(float(gap[-1]),2),max_heading_source_gap_mm=round(float(gap.max()),2),
                approx_yaw_disagreement_per_m_deg=round(float(err[-1]/max(.001,s[-1]/1000)),2))
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    runs=[];seen=set()
    for f in sorted(a.directory.glob('*.txt')):
        for h,r in extract(f):
            if len(r)<3 or not {'odom_heading_x10','imu_yaw_x10','odom_distance_mm','imu_valid','imu_bias_valid'}.issubset(h):continue
            digest=hashlib.sha256(np.asarray(r,dtype=np.float64).tobytes()).hexdigest()
            if digest in seen:continue
            seen.add(digest);runs.append(dict(source=f.name,sha256=digest,**stats(h,r)))
    a.output.write_text(json.dumps(dict(runs=runs,interpretation='Internal heading-source disagreement only; no external ground truth.'),ensure_ascii=False,indent=2))
    for x in runs:print(x)
if __name__=='__main__':main()
