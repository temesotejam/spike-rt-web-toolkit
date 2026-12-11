"""Extract regression fixtures from the archived 1058x719 course raster.
No resampling, recoloring or synthetic junctions.
"""
from pathlib import Path
from PIL import Image
import json,sys
# Pixel bounds in the R half of the inspected extracted raster.
REGIONS={
    "straight": (540,80,600,350),
    "outer_corner": (540,565,680,690),
    "large_curve": (760,375,935,600),
    "small_curve": (610,380,750,540),
    "outer_blue_junction": (920,465,1025,595),
    "inner_blue_junction": (700,380,800,510),
}
def main():
    src=Image.open(sys.argv[1]).convert("RGB")
    if src.size!=(1058,719): raise ValueError(src.size)
    out=Path(sys.argv[2]);out.mkdir(parents=True,exist_ok=True)
    manifest={}
    for side in ("R","L"):
        for name,(a,b,c,d) in REGIONS.items():
            box=(a,b,c,d) if side=="R" else (1058-c,b,1058-a,d)
            key=side+"_"+name
            crop=src.crop(box)
            crop.save(out/(key+".png"))
            manifest[key]={"bounds_px":box,"mm_per_px_provisional":4}
    (out/"fixtures.json").write_text(json.dumps(manifest,indent=2)+"\n")
if __name__=="__main__":main()
