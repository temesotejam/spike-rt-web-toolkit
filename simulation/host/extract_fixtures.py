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
    # Initial poses and checkpoints in full-image pixels; heading clockwise
    # from image +x. These are candidate test conditions, not validated runs.
    scenarios={
        "straight": ((570,110),90,(570,310)),
        "outer_corner": ((570,580),90,(650,660)),
        "large_curve": ((829,404),0,(914,490)),
        "small_curve": ((686,402),180,(628,460)),
        "outer_blue_junction": ((999,580),-90,(970,480)),
        "inner_blue_junction": ((775,423),140,(686,402)),
    }
    for side in ("R","L"):
        for name,(a,b,c,d) in REGIONS.items():
            box=(a,b,c,d) if side=="R" else (1058-c,b,1058-a,d)
            key=side+"_"+name
            crop=src.crop(box)
            crop.save(out/(key+".png"))
            start,heading,goal=scenarios[name]
            if side=="L":
                start=(1057-start[0],start[1]);goal=(1057-goal[0],goal[1])
                heading=(180-heading)%360
            manifest[key]={"bounds_px":box,"mm_per_px_provisional":4,
                           "start_px":start,"heading_image_deg":heading,
                           "checkpoint_px":goal,"checkpoint_radius_px":12,
                           "max_duration_s":20}
    (out/"fixtures.json").write_text(json.dumps(manifest,indent=2)+"\n")
if __name__=="__main__":main()
