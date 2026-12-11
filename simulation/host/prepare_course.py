"""Convert extracted course PNG into a C-compatible RGB raster.
Usage: python simulation/host/prepare_course.py course_lines_color.png output.ppm
"""
from pathlib import Path
import sys
from PIL import Image
def main():
    src,dst=map(Path,sys.argv[1:])
    im=Image.open(src).convert("RGB")
    if im.size != (1058,719):
        raise ValueError(f"Unexpected course dimensions: {im.size}")
    im.save(dst,format="PPM")
    print("COURSE RASTER",im.size,dst)
if __name__=="__main__":
    main()
