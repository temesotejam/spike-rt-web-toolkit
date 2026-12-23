"""Simulation-only numerical refinement with explicit, unmeasured assumptions.

Coordinates in the existing plant and evaluator stay in original 4 mm pixels.
The alternative optical surface uses a finer grid: signed-distance interpolation
of the existing extracted FRONT masks, and exact metric primitives for the
GRID. More numerical resolution is not more measured course information.
"""
import json
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, zoom

def refine_optical_surface(base, geo, layout_path, out, factor, line_width_mm, solid_red=False, area=False):
    if factor not in (2,4): raise ValueError('optical factor must be 2 or 4')
    h,w=base.shape[:2]
    # Pixel centres coincide at integer multiples of factor (no half-pixel shift).
    shape=((h-1)*factor+1,(w-1)*factor+1)
    rgb=np.full((*shape,3),255,np.uint8)
    if area:
        cover=np.zeros(shape,np.float32)
        pigment=np.zeros((*shape,3),np.float32)
    for color in [(0,0,0),(21,112,184),(217,56,53)]:
        mask=np.all(base==color,axis=2)
        signed=distance_transform_edt(mask)-distance_transform_edt(~mask)
        fine=zoom(signed,(shape[0]/h,shape[1]/w),order=1,prefilter=False)
        assert fine.shape==shape
        if area:
            # Local planar boundary approximation; continuous coverage of a
            # target square. Front source data are still coarse contours.
            fine=fine.astype(np.float32)
            dy,dx=np.gradient(fine)
            span=np.maximum(np.abs(dx)+np.abs(dy),1e-6)
            alpha=np.clip(.5+fine/span,0,1)
            cover+=alpha
            pigment+=alpha[:,:,None]*np.asarray(color,np.float32)
        else:
            rgb[fine>=0]=color
    if area:
        rgb=np.rint(pigment/np.maximum(1.,cover[:,:,None])+255*np.maximum(0.,1-cover[:,:,None])).astype(np.uint8)
        del cover,pigment
    layout=json.loads(layout_path.read_text())
    colors={'red':(217,56,53),'blue':(21,112,184),'yellow':(247,214,28),'green':(32,160,79)}
    # Exact centre coordinates, width and disc radii evaluated in old px units.
    half=line_width_mm/8
    for route,g in geo.items():
        xs,ys=g['xs'],g['ys']
        a=max(0,int(np.floor((min(xs)-9)*factor)))
        b=min(shape[1],int(np.ceil((max(xs)+9)*factor))+1)
        c=max(0,int(np.floor((min(ys)-9)*factor)))
        d=min(shape[0],int(np.ceil((max(ys)+9)*factor))+1)
        xx=np.arange(a,b)[None,:]/factor
        yy=np.arange(c,d)[:,None]/factor
        section=rgb[c:d,a:b]
        grid=np.zeros(section.shape[:2],bool)
        for x in xs:
            grid|=(np.abs(xx-x)<=half)&(yy>=min(ys))&(yy<=max(ys))
        for y in ys:
            grid|=(np.abs(yy-y)<=half)&(xx>=min(xs))&(xx<=max(xs))
        if area:
            # Exact interval overlap for an axis-aligned rectangle and a
            # pixel cell; union of the x/y bands. All coordinates in old px.
            q=.5/factor
            def interval(z,a,b):
                return np.clip((np.minimum(z+q,b)-np.maximum(z-q,a))/(2*q),0,1)
            ca=np.zeros(section.shape[:2],np.float32)
            for x in xs:
                aa=interval(xx,x-half,x+half)*interval(yy,min(ys),max(ys))
                ca=1-(1-ca)*(1-aa)
            for y in ys:
                aa=interval(yy,y-half,y+half)*interval(xx,min(xs),max(xs))
                ca=1-(1-ca)*(1-aa)
            section[:]=np.rint(section*(1-ca[:,:,None])).astype(np.uint8)
        else:
            section[grid]=0
        for i,y in enumerate(ys):
            for j,x in enumerate(xs):
                disk=(xx-x)**2+(yy-y)**2<=(27/4)**2
                color=colors[layout['courses'][route]['grid_colors_top_to_bottom'][i][j]]
                if area:
                    # 4x4 subpixel quadrature only near each circle.
                    radius=27/4
                    ai=max(0,int(np.floor((x-radius)*factor-a))-1);bi=min(section.shape[1],int(np.ceil((x+radius)*factor-a))+2)
                    ci=max(0,int(np.floor((y-radius)*factor-c))-1);di=min(section.shape[0],int(np.ceil((y+radius)*factor-c))+2)
                    X=xx[:,ai:bi];Y=yy[ci:di,:]
                    alpha=np.zeros((di-ci,bi-ai),np.float32)
                    for ox in (-.375,-.125,.125,.375):
                        for oy in (-.375,-.125,.125,.375):
                            alpha+=((X+ox/factor-x)**2+(Y+oy/factor-y)**2<=radius**2)/16.
                    sub=section[ci:di,ai:bi]
                    sub[:]=np.rint(sub*(1-alpha[:,:,None])+np.asarray(color)*alpha[:,:,None]).astype(np.uint8)
                else:
                    section[disk]=color
        if solid_red:
            x,y=g['red'];rr=37.5/4
            a0=max(0,int((x-rr-1)*factor));b0=min(shape[1],int((x+rr+1)*factor)+1)
            c0=max(0,int((y-rr-1)*factor));d0=min(shape[0],int((y+rr+1)*factor)+1)
            xx0=np.arange(a0,b0)[None,:]/factor;yy0=np.arange(c0,d0)[:,None]/factor
            rgb[c0:d0,a0:b0][(xx0-x)**2+(yy0-y)**2<=rr**2]=colors['red']
    # PPM exact, no lossy compression; output image is only used by the sensor.
    path=out/'optical_surface.ppm'
    Image.fromarray(rgb).save(path)
    return path
