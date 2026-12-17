"""Optional 20 mm nominal black-line model at the provisional 4 mm/px scale.

The participant-reported line width is not verified official geometry.
Keep the original raster and reference route; add black pixels only
where the 5-pixel-wide centerline envelope extends beyond the raster.
Preserve blue/red markings and existing overlap widths. Do not claim
that this approximates a dimensionally accurate competition mat.
"""
import argparse
from pathlib import Path
import cv2
import numpy as np
from PIL import Image
from build_ordered_competition_route import zhang_suen_thinning

def widen_black(image):
    black = np.all(image == (0,0,0), axis=2)
    blue = np.all(image == (21,112,184), axis=2)
    red = np.all(image == (217,56,53), axis=2)
    skeleton = zhang_suen_thinning(black | blue)
    black_centers = skeleton & black
    # 5 pixels across axis-aligned lines, disk approximation on diagonals.
    d = cv2.distanceTransform((~black_centers).astype(np.uint8), cv2.DIST_L2, 5)
    added = (d <= 2.01) & ~black & ~blue & ~red
    out = image.copy()
    out[added] = (0,0,0)
    assert np.array_equal(out[blue],image[blue]) and np.array_equal(out[red],image[red])
    return out, int(added.sum())

if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("dest", type=Path)
    a=p.parse_args()
    new,count=widen_black(np.asarray(Image.open(a.source).convert("RGB")))
    a.dest.parent.mkdir(parents=True,exist_ok=True)
    Image.fromarray(new).save(a.dest)
    print("20 mm nominal width stress raster; added black pixels",count)
