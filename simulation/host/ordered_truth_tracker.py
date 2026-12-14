"""Closed-loop truth-pose tracking of the fixed ordered sensor-row path."""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from competition_route_sensor_oracle import sample_sensor, classify, CALIBRATION

DT = 0.01
TAU = 0.110773
SCALE = 4.0
FORWARD = 35.0
TRACK = 144.0
WHEEL = math.pi * 88 / 360
LIMIT = 225 * WHEEL

def simulate(image, path, speed, offset):
    tangent = np.gradient(path, axis=0)
    tangent /= np.maximum(np.linalg.norm(tangent, axis=1)[:,None], 1e-9)
    normal = np.column_stack((tangent[:,1], -tangent[:,0]))
    target = path + offset * normal
    heading = math.atan2(tangent[0,1], tangent[0,0])
    pos = target[0]*SCALE - FORWARD*np.array([math.cos(heading),math.sin(heading)])
    vl = vr = 0.0
    index = 0
    records = []
    for tick in range(60000):
        forward = np.array([math.cos(heading), math.sin(heading)])
        side = np.array([forward[1], -forward[0]])
        sensor = pos + FORWARD*forward
        # Local, sequential progress: never jump to a nearby later loop.
        while index+1 < len(target) and np.linalg.norm(sensor-target[index]*SCALE) < 5:
            index += 1
        error = target[index]*SCALE-sensor
        if index == len(target)-1 and np.linalg.norm(error)<5:
            break
        # Pursue the next sequential point, rather than balancing a forward
        # feed-forward term against a fixed waypoint at a corner.
        distance = float(np.linalg.norm(error))
        desired = error * min(5.0, speed/max(distance, 1e-9))
        v = float(desired @ forward)
        omega = float(desired @ (-side))/FORWARD
        left, right = v+omega*TRACK/2, v-omega*TRACK/2
        factor = min(1, LIMIT/max(abs(left),abs(right),1e-9))
        decay = math.exp(-DT/TAU)
        vl = left*factor+(vl-left*factor)*decay
        vr = right*factor+(vr-right*factor)*decay
        yaw = (vl-vr)/TRACK
        pos += (vl+vr)/2*DT*np.array([math.cos(heading+yaw*DT/2),math.sin(heading+yaw*DT/2)])
        heading += yaw*DT
        if tick%5==0:
            forward = np.array([math.cos(heading),math.sin(heading)])
            side = np.array([forward[1],-forward[0]])
            sensor = pos+FORWARD*forward
            _, l = sample_sensor(image, *((sensor+12*side)/SCALE), CALIBRATION["left"])
            _, r = sample_sensor(image, *((sensor-12*side)/SCALE), CALIBRATION["right"])
            records.append(dict(time_s=tick*DT, index=index, x_px=pos[0]/SCALE,y_px=pos[1]/SCALE,
                sensor_x_px=sensor[0]/SCALE,sensor_y_px=sensor[1]/SCALE,
                left=l,right=r,S=l+r,D=l-r,state=classify(l,r),
                error_mm=float(np.linalg.norm(sensor-target[index]*SCALE))))
    return records, dict(completed=bool(index==len(target)-1 and np.linalg.norm(error)<5), progress=index/(len(target)-1),
        final_error_mm=float(np.linalg.norm(error)), duration_s=tick*DT,
        both_white_fraction=sum(r["state"]=="BOTH_WHITE" for r in records)/max(1,len(records)),
        samples=len(records),speed_mm_s=speed,offset_px=offset)

def main():
    image=Image.open(sys.argv[1]).convert("RGB")
    route_dir, out=map(Path,sys.argv[2:])
    out.mkdir(parents=True,exist_ok=True)
    summary={}
    for name in ("left_route","right_route"):
        with (route_dir/(name+"_ordered_route.csv")).open() as f:
            path=np.array([(float(r["x_px"]),float(r["y_px"])) for r in csv.DictReader(f)])
        summary[name]=[]
        for speed in (60,100):
            for offset in (-2,0,2):
                rows, metrics=simulate(image,path,speed,offset)
                summary[name].append(metrics)
                stem=f"{name}_{speed}_{offset}"
                with (out/(stem+".csv")).open("w") as f:
                    writer=csv.DictWriter(f,fieldnames=list(rows[0]))
                    writer.writeheader()
                    writer.writerows(rows)
                overlay=image.copy()
                draw=ImageDraw.Draw(overlay)
                draw.line([tuple(p) for p in path],fill="green",width=2)
                draw.line([(r["sensor_x_px"],r["sensor_y_px"]) for r in rows],fill="magenta",width=2)
                overlay.save(out/(stem+".png"))
    (out/"summary.json").write_text(json.dumps(summary,indent=2))
    print("TRUTH POSE TRACKING",json.dumps(summary))

if __name__=="__main__":
    main()
