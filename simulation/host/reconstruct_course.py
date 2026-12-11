"""Reconstruct the four-color course from extracted contour coordinates."""
import json,sys
import cv2
import numpy as np
def main():
    data=json.load(open(sys.argv[1]))
    w,h=data["width"],data["height"]
    image=np.full((h,w,3),255,np.uint8)
    for i,name in enumerate(("black","blue","red"),1):
        regions=data["regions"][name]
        contours=[np.asarray(r["points"],dtype=np.int32).reshape(-1,1,2) for r in regions]
        mask=np.zeros((h,w),np.uint8)
        cv2.drawContours(mask,contours,-1,255,cv2.FILLED)
        image[mask!=0]=data["palette"][i][::-1]
    if not cv2.imwrite(sys.argv[2],image):raise RuntimeError("PNG write failed")
    print("COURSE RECONSTRUCTED",w,h)
if __name__=="__main__":main()
