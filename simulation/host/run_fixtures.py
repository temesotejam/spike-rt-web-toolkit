"""Run original firmware on extracted competition course scenarios."""
import json, subprocess, sys, csv
from pathlib import Path
from PIL import Image, ImageDraw
def main():
    exe, png, ppm, manifest, out = map(Path,sys.argv[1:])
    out.mkdir(parents=True,exist_ok=True)
    results={}
    for name,c in json.loads(manifest.read_text()).items():
        sx,sy=c["start_px"]; gx,gy=c["checkpoint_px"]
        args=[str(exe.resolve()),"run","plant","long",str(ppm.resolve()),str(sx),str(sy),str(c["heading_image_deg"]),str(gx),str(gy),str(c["checkpoint_radius_px"]),str(c["max_duration_s"])]
        run=subprocess.run(args,capture_output=True,text=True,timeout=15)
        rows=[list(map(float,l.split(",")[1:])) for l in run.stdout.splitlines() if l.startswith("TRACE,")]
        with (out/(name+".csv")).open("w") as f:
            w=csv.writer(f);w.writerow(["time_us","x_mm","y_mm","heading_rad","left_dps","right_dps"]);w.writerows(rows)
        (out/(name+".log")).write_text(run.stderr)
        im=Image.open(png).convert("RGB");draw=ImageDraw.Draw(im)
        pts=[(sx+r[1]/4,sy-r[2]/4) for r in rows]
        if len(pts)>1:draw.line(pts,fill=(0,180,0),width=3)
        draw.ellipse((gx-4,gy-4,gx+4,gy+4),outline=(255,100,0),width=2)
        if pts:
            x,y=pts[-1];draw.ellipse((x-4,y-4,x+4,y+4),fill=(255,0,255))
        im.save(out/(name+"_overlay.png"))
        results[name]={"exit_code":run.returncode,"checkpoint":"HOST CHECKPOINT 1" in run.stdout,"line_lost":"BOUNDARY recovery limit" in run.stderr,"samples":len(rows)}
    (out/"competition_metrics.json").write_text(json.dumps(results,indent=2))
    print(json.dumps(results))
    if any(v["exit_code"]!=0 or not v["samples"] for v in results.values()):raise SystemExit(1)
if __name__=="__main__":main()
