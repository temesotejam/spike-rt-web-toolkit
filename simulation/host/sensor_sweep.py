"""Measure lateral observability using the host raster sensor geometry."""
import csv,sys,math
from PIL import Image
im=Image.open(sys.argv[1]).convert("RGB")
def sample(x,y):
    px=math.floor(x+0.5);py=math.floor(y+0.5)
    return sum(sum(im.getpixel((px+dx,py+dy))) for dx in (-1,0,1) for dy in (-1,0,1))/6885*100
with open(sys.argv[2],"w") as f:
    w=csv.writer(f);w.writerow(["offset_mm","left_norm","right_norm","difference","sum"])
    for offset in range(-48,49):
        l=sample(570+(offset+12)/4,200)
        r=sample(570+(offset-12)/4,200)
        w.writerow([offset,l,r,l-r,l+r])
        if offset%4==0:print("SENSOR_SWEEP",offset,round(l,1),round(r,1),round(l-r,1))
