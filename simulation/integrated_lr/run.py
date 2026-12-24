"""Full L/R simulation using the actual two firmware C controllers and one optical host plant."""
from pathlib import Path
import argparse, csv, ctypes, ctypes.util, json, math, os, re, subprocess, tempfile
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt, map_coordinates
from dataclasses import asdict
from realism_profiles import Model

# 37308 CAD envelope; footprint estimate at 16 mm reference height.
SENSOR_BODY_MM=(23.6,24.0,23.2)
SENSOR_SPACING_MM=24.0
SENSOR_FOOTPRINT_MM=14.0
SENSOR_FOOTPRINT_RANGE_MM=(12.0,16.0)
SENSOR_REFERENCE_HEIGHT_MM=16.0
SENSOR_SAMPLE_HZ=100
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
DEFAULT_APP=ROOT/'apps/assignments/PID_Line_Tracer_V2_G_Field'
DEFAULT_POST=ROOT/'apps/assignments/Post_Line_Trace_LR/Post_Line_Trace_LR.c'

def skeleton(binary):
    image=binary.astype(np.uint8)
    while True:
        changed=False
        for phase in (0,1):
            p2=image[:-2,1:-1];p3=image[:-2,2:];p4=image[1:-1,2:];p5=image[2:,2:]
            p6=image[2:,1:-1];p7=image[2:,:-2];p8=image[1:-1,:-2];p9=image[:-2,:-2]
            center=image[1:-1,1:-1]; ns=(p2,p3,p4,p5,p6,p7,p8,p9)
            count=sum(ns);transitions=sum((ns[i]==0)&(ns[(i+1)%8]==1) for i in range(8))
            a=(p2*p4*p6==0) if phase==0 else (p2*p4*p8==0)
            b=(p4*p6*p8==0) if phase==0 else (p2*p6*p8==0)
            rm=(center==1)&(count>=2)&(count<=6)&(transitions==1)&a&b
            if rm.any():center[rm]=0;changed=True
        if not changed:return image.astype(bool)

def contour_mask(regions,h,w):
    contours=[np.asarray(r["points"],dtype=np.int32).reshape(-1,2) for r in regions]
    mask=np.zeros((h,w),np.uint8)
    try:
        import cv2
        cv2.drawContours(mask,[c.reshape(-1,1,2) for c in contours],-1,255,cv2.FILLED)
    except ImportError:
        # Same OpenCV fillPoly implementation with the C API on hosts without cv2.
        core=ctypes.CDLL(ctypes.util.find_library("opencv_core"))
        img=ctypes.CDLL(ctypes.util.find_library("opencv_imgproc"))
        class Scalar(ctypes.Structure):_fields_=[("val",ctypes.c_double*4)]
        core.cvCreateMatHeader.restype=ctypes.c_void_p
        core.cvCreateMatHeader.argtypes=[ctypes.c_int]*3
        core.cvSetData.argtypes=[ctypes.c_void_p,ctypes.c_void_p,ctypes.c_int]
        core.cvReleaseMat.argtypes=[ctypes.POINTER(ctypes.c_void_p)]
        img.cvFillPoly.argtypes=[ctypes.c_void_p,ctypes.POINTER(ctypes.c_void_p),
                                  ctypes.POINTER(ctypes.c_int),ctypes.c_int,Scalar,ctypes.c_int,ctypes.c_int]
        hdr=ctypes.c_void_p(core.cvCreateMatHeader(h,w,0))
        core.cvSetData(hdr,mask.ctypes.data,w)
        ptrs=(ctypes.c_void_p*len(contours))(*[c.ctypes.data for c in contours])
        lens=(ctypes.c_int*len(contours))(*[len(c) for c in contours])
        img.cvFillPoly(hdr,ptrs,lens,len(contours),Scalar((ctypes.c_double*4)(255,0,0,0)),8,0)
        core.cvReleaseMat(ctypes.byref(hdr))
    return mask!=0

def raster(out,solid_red=False,model=Model()):
    raw=json.loads((HERE/'course_regions.json').read_text());h,w=raw['height'],raw['width']
    rgb=np.full((h,w,3),255,np.uint8)
    for j,name in enumerate(('black','blue','red'),1):
        mask=contour_mask(raw['regions'][name],h,w);rgb[mask]=raw["palette"][j]
    Image.fromarray(rgb.copy()).save(out/'original_lines.png')
    black=(rgb==[0,0,0]).all(2);blue=(rgb==[21,112,184]).all(2);red=(rgb==[217,56,53]).all(2)
    center=skeleton(black|blue)&black
    expanded=(distance_transform_edt(~center)<=model.line_width_mm/8.-.49)&~blue&~red
    if model.line_width_mm!=20:rgb[black]=255
    rgb[expanded]=0
    # Save line-only reference for strict first-stage evaluation.
    base=rgb.copy();Image.fromarray(base).save(out/'line_only.png')
    im=Image.fromarray(rgb);d=ImageDraw.Draw(im)
    layout=json.loads((HERE/'post-line-trace-course.json').read_text())
    scale=layout['coordinate_system']['nominal_mm_per_px']/4*model.grid_scale
    wp=json.loads((HERE/'competition_route_waypoints.json').read_text())['routes']
    geometry={}
    colors={"red":(217,56,53),"blue":(21,112,184),"yellow":(247,214,28),"green":(32,160,79)}
    grid_width=max(1,round(model.line_width_mm/4))
    for name,course in layout["courses"].items():
        route="left_route" if name=="L" else "right_route"
        # Actual red contour centre, not waypoint #9 (waypoint is before red).
        outer=[r for r in raw['regions']['red'] if r['parent']==-1]
        outer.sort(key=lambda r:np.asarray(r['points'])[:,0].mean())
        pts=np.asarray(outer[0 if name=='L' else -1]['points'])
        rx,ry=(pts.min(0)+pts.max(0))/2
        ox,oy=course["red_goal_px"]
        # The two data sources have slightly different crop/origin; anchor
        # at the corresponding first red marker and use their nominal scales.
        xy=lambda a,b:(rx+(a-ox)*scale,ry+(b-oy)*scale)
        xs=[xy(x,oy)[0] for x in course['grid_x_px']]
        ys=[xy(ox,y)[1] for y in course['grid_y_px']]
        for x in xs:d.line((round(x),round(ys[0]),round(x),round(ys[-1])),fill=(0,0,0),width=grid_width)
        for y in ys:d.line((round(xs[0]),round(y),round(xs[-1]),round(y)),fill=(0,0,0),width=grid_width)
        for i,y in enumerate(ys):
            for j,x in enumerate(xs):
                q=27/4;d.ellipse((x-q,y-q,x+q,y+q),fill=colors[course["grid_colors_top_to_bottom"][i][j]])
        if solid_red:
            q=37.5/4;d.ellipse((rx-q,ry-q,rx+q,ry+q),fill=colors['red'])
        a,b,c,e=course['bonus_cell']['bounds_px'];lo=xy(a,b);hi=xy(c,e)
        geometry[name]={"red":[rx,ry],"xs":xs,"ys":ys,"bounds":[*lo,*hi]}
    im.save(out/'course.png');im.save(out/'course.ppm')
    return base,geometry,wp

def reference_paths(out):
    # Previous simulation's exact ordered route generator; fallback EDT only
    # if cv2 Python bindings are absent. This is an evaluation reference.
    import sys, types
    try:import cv2
    except ImportError:
        sys.modules['cv2']=types.SimpleNamespace(DIST_L2=2,distanceTransform=lambda a,*args:distance_transform_edt(a!=0))
    import build_ordered_competition_route as ordered
    old=sys.argv
    try:
        sys.argv=['ordered',str(out/'original_lines.png'),str(HERE/'competition_route_waypoints.json'),str(out/'reference')]
        ordered.main()
    finally:sys.argv=old
    refs={}
    for route in ('left_route','right_route'):
        with (out/'reference'/f'{route}_ordered_route.csv').open() as f:
            refs[route]=np.array([[float(z['x_px']),float(z['y_px']),float(z['heading_image_deg'])] for z in csv.DictReader(f)])
    return refs

def compile_host(app,post,work,front_policy=0,candidate_front="baseline",candidate_post="baseline"):
    inc=work/'inc';inc.mkdir()
    names=['kernel.h','kernel_cfg.h','t_syslog.h','syssvc/serial.h','serial/serial.h']
    names+=['spike/pup/'+s+'.h' for s in ('motor','colorsensor','forcesensor')]
    names+=['spike/hub/'+s+'.h' for s in ('button','battery','display','speaker','light','imu')]
    for n in names:
        p=inc/n;p.parent.mkdir(parents=True,exist_ok=True);p.write_text('#include "host_spike.h"\n')
    source=(app/'PID_Line_Tracer_V2_G_Field.c').read_text()
    from front_candidate import patch_front
    source=patch_front(source,front_policy)
    from stability_candidate import patch_front as stable_front, patch_post as stable_post
    from field_candidate import VARIANTS, patch_front as field_front, instrument
    from branch_v6 import VARIANTS as BVAR, patch_front as branch_front
    from lap_v7 import VARIANTS as LVAR, patch_front as lap_front
    from yaw_v8 import VARIANTS as YVAR, patch_front as yaw_front
    from landmark_v8 import VARIANTS as AVAR, patch_front as anchor_front
    from gain_v8 import VARIANTS as GAINVAR, patch_front as gain_front
    from front_v10 import VARIANTS as V10VAR,patch as v10_front
    from front_v11 import VARIANTS as V11VAR,patch as v11_front
    source=v11_front(source,candidate_front) if candidate_front in V11VAR else v10_front(source,candidate_front) if candidate_front in V10VAR else source if candidate_front=="ported-v9-fused" else gain_front(source,candidate_front) if candidate_front in GAINVAR else anchor_front(source,candidate_front) if candidate_front in AVAR else yaw_front(source,candidate_front) if candidate_front in YVAR else lap_front(source,candidate_front) if candidate_front in LVAR else branch_front(source,candidate_front) if candidate_front in BVAR else field_front(source,candidate_front) if candidate_front in VARIANTS else stable_front(source,candidate_front)
    source=instrument(source)
    # Override the included post C only within the temporary compiler directory.
    from grid_v6 import VARIANTS as GVAR, patch_post as grid_post, flags as grid_flags
    from grid_v9 import VARIANTS as G9VAR, patch_post as grid9_post
    (work/"Post_Line_Trace_LR.c").write_text(grid9_post(post.read_text(),candidate_post) if candidate_post in G9VAR else grid_post(post.read_text(),candidate_post) if candidate_post in GVAR else stable_post(post.read_text(),candidate_post))
    anchor='            const field_goal_status_t goal = field_goal_update(&field_goal, armed, red,'
    assert source.count(anchor)==1,"front handoff anchor changed — review required"
    hook='''            if (armed && !red && imu_estimator.bias_valid) {
                extern void integrated_front_observe(int,float,float,float,float,int);
                integrated_front_observe(right_boundary?-1:1,odometry.distance_mm,imu_estimator.yaw_deg,
                    normalized_left,normalized_right, color_left.color != COLOR_CLASS_BLUE && color_right.color != COLOR_CLASS_BLUE);
            }
            if (armed && red) {
                /* Do not pass a collapsed adaptive contrast to the grid.
                 * At less than half of the live stationary calibration span,
                 * use that sensor's original measured white/black pair. */
                extern void integrated_red_handoff(int,float,float,float,float,float,float);
                if (!imu_estimator.bias_valid) { pup_motor_brake(motor_left); pup_motor_brake(motor_right); syslog(LOG_ERROR,"INTEGRATED IMU invalid"); break; }
                integrated_red_handoff(right_boundary?-1:1,imu_estimator.yaw_deg,imu_estimator.z_bias_dps,
                    (adaptive_white_left-adaptive_black_left >= .5f*(saved_calibration.white_left-saved_calibration.black_left))?adaptive_white_left:saved_calibration.white_left,
                    (adaptive_white_left-adaptive_black_left >= .5f*(saved_calibration.white_left-saved_calibration.black_left))?adaptive_black_left:saved_calibration.black_left,
                    (adaptive_white_right-adaptive_black_right >= .5f*(saved_calibration.white_right-saved_calibration.black_right))?adaptive_white_right:saved_calibration.white_right,
                    (adaptive_white_right-adaptive_black_right >= .5f*(saved_calibration.white_right-saved_calibration.black_right))?adaptive_black_right:saved_calibration.black_right);
            }
'''
    if candidate_front in (*YVAR,*AVAR,*GAINVAR) and candidate_front.endswith('handoff'):
        hook=hook.replace('imu_estimator.yaw_deg','(imu_estimator.yaw_deg-yaw_observer.g_off)')
        hook=hook.replace('imu_estimator.z_bias_dps,','(imu_estimator.z_bias_dps+yaw_observer.g_bias),')
    if candidate_front in ("gain-c-fused","gain-c-fused-straight","ported-v9-fused",*V10VAR,*V11VAR):
        # The post controller uses relative yaw. Transfer the same wheel-primary
        # estimate used for the recent front tangent, not an inconsistent raw
        # accumulated gyro heading. Retain its stationary gyro re-calibration.
        hook=hook.replace('imu_estimator.yaw_deg','(route_heading.yaw_deg+dt*route_heading.rate_dps)')
        hook=hook.replace('imu_estimator.z_bias_dps,','(imu_estimator.z_bias_dps+yaw_observer.g_bias),')
    (work/'front.c').write_text(source.replace(anchor,hook+anchor))
    host=(HERE/'host_spike_lr_optical.c').read_text()
    host=host.replace('int main(int argc,char **argv){','#include "bridge.c"\nint main(int argc,char **argv){')
    (work/'host.c').write_text(host)
    exe=work/'integrated'
    extra_flags=['-DSIM_STABLE_TANGENT=1','-DSIM_GRID_CHROMA=30','-DSIM_GRID_TIMED=1','-DSIM_GRID_FUSION=0.25']
    subprocess.run(['cc','-std=c11','-O2','-Werror=implicit-function-declaration',*extra_flags,'-I',str(inc),'-I',str(work),'-I',str(HERE),
                    '-I',str(app),'-I',str(post.parent),str(work/'front.c'),str(work/'host.c'),'-lm','-o',str(exe)],check=True)
    return exe

def footprint(x,y,heading,forward,spacing_mm=SENSOR_SPACING_MM,front_extra_mm=0):
    co,si=math.cos(heading),math.sin(heading)
    return [(x+(f*co-l*si)/4,y-(f*si+l*co)/4) for a,b,c,d in
            [(-68,max(63,forward+15)+front_extra_mm,-56,56),(-44,44,-84,-60),(-44,44,60,84),
             # Sensor bodies (24 mm conservative square projection), inside
             # the pre-existing enclosing front/body rectangle.
             *[(forward-max(SENSOR_BODY_MM)/2,forward+max(SENSOR_BODY_MM)/2,
                l-max(SENSOR_BODY_MM)/2,l+max(SENSOR_BODY_MM)/2)
               for l in (-spacing_mm/2,spacing_mm/2)]]
            for f in (a,b) for l in (c,d)]

def run(exe,out,base,geo,wp,refs,route,forward,controller,disturbance="nominal",policy=0,front_policy=0,footprint_mm=SENSOR_FOOTPRINT_MM,spacing_mm=SENSOR_SPACING_MM,model=Model()):
    name="left_route" if route=='L' else "right_route";items=wp[name];start=items[0];goal=items[-1]
    sx,sy=start['point_px'];hd=float(start['heading_image_deg'])
    # Reproduce course start placement from previous validated tests.
    lat=28 if route=='R' else 0
    env={k:v for k,v in os.environ.items() if not k.startswith("HOST_")}
    params={"HOST_FIELD_MODE":"1","HOST_BOUNDARY_MODE":"RIGHT" if route=='R' else "LEFT",
       "HOST_START_WAIT_US":"1500000","HOST_SENSOR_CENTER_SPACING_MM":str(spacing_mm),"HOST_OPTICAL_MODEL":"2",
       "HOST_OPTICAL_FOOTPRINT_MM":str(footprint_mm),"HOST_OPTICAL_SIGMA_MM":str(footprint_mm/4),"HOST_OPTICAL_SURROUND":".2","HOST_SENSOR_FORWARD_MM":str(forward),
       "INTEGRATED_CONTROLLER_FORWARD_MM":str(controller),"INTEGRATED_POLICY":str(policy)}
    if disturbance=="compound":
        lat+=3;hd+=2
        params.update(HOST_WHEEL_SCALE_L="1.0045",HOST_WHEEL_SCALE_R=".9955",
                      HOST_GYRO_DRIFT_DPS=".12",HOST_LIGHT_START_S="12",HOST_LIGHT_DURATION_S="185",
                      HOST_LIGHT_OFFSET="2",HOST_LIGHT_GAIN_DELTA=".02",HOST_LIGHT_NOISE=".25")
    elif disturbance=="inverse":
        # Held-out sign-reversed start, wheel, gyro and illumination perturbations.
        lat-=3;hd-=2
        params.update(HOST_WHEEL_SCALE_L=".9955",HOST_WHEEL_SCALE_R="1.0045",
                      HOST_GYRO_DRIFT_DPS="-.12",HOST_LIGHT_START_S="12",HOST_LIGHT_DURATION_S="185",
                      HOST_LIGHT_OFFSET="-2",HOST_LIGHT_GAIN_DELTA="-.02",HOST_LIGHT_NOISE=".25",
                      HOST_LIGHT_SEED="17")
    elif disturbance=="postlight":
        # Delayed lighting, unequal sensors, modest wheel/track errors. No
        # physically measured tolerances are implied by these hypotheses.
        lat+=1.5;hd-=1
        params.update(HOST_WHEEL_SCALE_L=".998",HOST_WHEEL_SCALE_R="1.002",
                      HOST_GYRO_DRIFT_DPS=".08",HOST_TRACK_SCALE="1.005",HOST_MOTOR_TAU=".115",
                      HOST_LIGHT_START_S="100",HOST_LIGHT_DURATION_S="45",HOST_LIGHT_RAMP_S="2",
                      HOST_LIGHT_OFFSET="-2",HOST_LIGHT_GAIN_DELTA="-.025",HOST_LIGHT_ASYM=".4",
                      HOST_LIGHT_NOISE=".20",HOST_LIGHT_SEED="29")
    elif disturbance.startswith("real"):
        # Explicit hypothesis scenarios. Not fitted tolerances or probabilities:
        # the real logs compare encoder/IMU, not ground truth.
        # Deterministic seeds, signed initial yaw/offset, full-run rolling slip,
        # differential motor response, asynchronous optical sampling, gyro drift.
        sign=-1 if disturbance in ("real_b","real_d","real_f","real_h","real_j","real_l","real_n","real_p","real_r","real_t","real_v","real_x") else 1
        seed={"real_a":103,"real_b":271,"real_c":499,"real_d":733,"real_e":811,"real_f":977,"real_g":1237,"real_h":1429,"real_i":1709,"real_j":1901,"real_k":2039,"real_l":2311,"real_m":2671,"real_n":2903,"real_o":3163,"real_p":3461,"real_q":3761,"real_r":4093,"real_s":4421,"real_t":4783,"real_u":5099,"real_v":5471,"real_w":5801,"real_x":6199}[disturbance]
        heavy=disturbance in ("real_c","real_d","real_e","real_f","real_g","real_h","real_i","real_j","real_k","real_l","real_m","real_n","real_o","real_p","real_q","real_r","real_s","real_t","real_u","real_v","real_w","real_x")
        lat+=sign*(3 if not heavy else 5);hd+=sign*(1.5 if not heavy else 2.5)
        delta=.0038 if not heavy else .006
        rx,ry=geo[route]["red"]
        # Cup proxy deliberately has independent sign from course direction.
        params.update(HOST_REALISM="1",HOST_REALISM_SEED=str(seed),
          HOST_WHEEL_SCALE_L=str(1+sign*delta),HOST_WHEEL_SCALE_R=str(1-sign*delta),
          HOST_TRACK_SCALE=str(1+sign*.008),HOST_MOTOR_TAU_ASYM=str(sign*.12),
          HOST_LOW_SPEED_RIPPLE=".06",HOST_ROLLING_WANDER=".035",
          HOST_SLIP_BURST=".045" if not heavy else ".075",
          HOST_GYRO_DRIFT_DPS=str(sign*.09),HOST_GYRO_NOISE_DPS=".25" if not heavy else ".5",
          HOST_GYRO_WANDER_DPS=".10" if not heavy else ".19",
          HOST_SENSOR_PERIOD_B_MS="8" if sign>0 else "12",HOST_SENSOR_PERIOD_D_MS="12" if sign>0 else "8",
          HOST_SENSOR_DELAY_B_MS="4" if sign>0 else "7",HOST_SENSOR_DELAY_D_MS="7" if sign>0 else "4",
          HOST_SENSOR_SKEW_MM=str(sign*.15 if not heavy else sign*.30),
          HOST_LIGHT_START_S="8",HOST_LIGHT_DURATION_S="220",HOST_LIGHT_RAMP="3",
          HOST_LIGHT_OFFSET=str(sign*1.5),HOST_LIGHT_GAIN_DELTA=str(sign*.018),
          HOST_LIGHT_ASYM=str(sign*.3),HOST_LIGHT_NOISE=".4" if not heavy else ".65",HOST_LIGHT_SEED=str(seed),
          HOST_CUP_YAW_DEG=str(sign*(2.0 if not heavy else 4.0)),HOST_CUP_X=str(rx),HOST_CUP_Y=str(ry))
        if disturbance in ("real_s","real_t","real_u","real_v","real_w","real_x"):
            # Independent sign combinations, asynchronous optical timing
            # not simply mirrored with the wheel-scale or starting pose.
            params.update(HOST_GYRO_DRIFT_DPS=str(-sign*.09),HOST_LIGHT_OFFSET=str(-sign*1.5),
                HOST_LIGHT_GAIN_DELTA=str(-sign*.018),HOST_LIGHT_ASYM=str(-sign*.3),
                HOST_SENSOR_PERIOD_B_MS="9",HOST_SENSOR_PERIOD_D_MS="13",
                HOST_SENSOR_DELAY_B_MS="7",HOST_SENSOR_DELAY_D_MS="5")
        if disturbance in ("real_w","real_x"):
            # Common wheel-scale uncertainty accumulates distance error even
            # with equal average drive command. Independent gyro/lighting signs
            # above remain; all amplitudes are unmeasured stress hypotheses.
            params.update(HOST_WHEEL_SCALE_L=str((1+sign*.008)*(1+sign*delta)),
                          HOST_WHEEL_SCALE_R=str((1+sign*.008)*(1-sign*delta)))


    a=math.radians(float(start['heading_image_deg']))
    # Preserve the prior sensor-relative placement when changing the ONE
    # physical mounting position for the entire run, not just at the seam.
    longitudinal=35-forward
    sx+=(-math.sin(a)*lat+math.cos(a)*longitudinal)/4
    sy+=(math.cos(a)*lat+math.sin(a)*longitudinal)/4
    params.update(model.plant_parameters(route,disturbance,forward,footprint_mm,geo))
    from field_profiles import parameters as field_parameters
    params.update(field_parameters(model.field_profile,disturbance,params,route))
    if model.optical_factor>1:
        params["HOST_OPTICAL_SURFACE"]=str(out/'optical_surface.ppm')
    env.update(params)
    args=[str(exe),'run','plant','long',str(out/'course.ppm'),str(sx),str(sy),str(hd),
          *map(str,goal['point_px']),str(goal.get('goal_radius_px',12)), "240"]
    p=subprocess.run(args,env=env,capture_output=True,text=True,timeout=90)
    key=f"{route}_{forward:g}_{controller:g}_{disturbance}" + (f"_spot{footprint_mm:g}_spacing{spacing_mm:g}" if (footprint_mm,spacing_mm)!=(SENSOR_FOOTPRINT_MM,SENSOR_SPACING_MM) else "")
    (out/(key+'.stdout')).write_text(p.stdout);(out/(key+'.log')).write_text(p.stderr)
    traces=[];stages=[];res=None;odom=None;cups={};sensor_audit={}
    for l in p.stdout.splitlines():
        t=l.split(',')
        if t[0]=='TRACE':
            z=list(map(float,t[1:]));traces.append((z[0],sx+z[1]/4,sy-z[2]/4,z[3],z[4],z[5],z[6],z[7]))
        if t[0]=='STAGE':
            stages.append(dict(time_us=int(t[1]),stage=t[2],x_count=int(t[3]),y_count=int(t[4]),retry=int(t[5]),
                x=sx+float(t[6])/4,y=sy-float(t[7])/4,heading=float(t[8]),enc_L=float(t[9]),enc_R=float(t[10]),
                speed_L=float(t[11]),speed_R=float(t[12])))
        if t[0]=='ODOM':
            odom=dict(zip(("true_mm","encoder_mm","true_yaw_deg","encoder_yaw_deg"),map(float,t[1:])))
        if t[0]=='SENSORSTAT':
            sensor_audit['L' if t[1]=='0' else 'R']=dict(zip(
                ('captures','reads','repeated_reads','max_age_us','mean_age_us','min_age_us','future_reads'),
                map(float,t[2:])))
        if t[0]=='CUP':
            cups['red' if t[1]=='0' else 'grid']=dict(radius_mm=float(t[2]),contact_episodes=int(t[3]),contact_steps=int(t[4]),
                initial_px=[sx+float(t[5])/4,sy-float(t[6])/4],final_px=[sx+float(t[7])/4,sy-float(t[8])/4],
                displacement_mm=math.hypot(float(t[7])-float(t[5]),float(t[8])-float(t[6])),min_clearance_mm=float(t[9]))
        if t[0]=='RESULT':
            res=dict(reason=t[1],nx=int(t[2]),ny=int(t[3]),retries=int(t[4]),music=bool(int(t[5])),
                x=sx+float(t[6])/4,y=sy-float(t[7])/4,heading=float(t[8]),vl=float(t[9]),vr=float(t[10]),time=float(t[11]))
    with (out/(key+'.csv')).open('w') as f:
        writer=csv.writer(f);writer.writerow(['time_us','x_px','y_px','heading_rad','left_dps','right_dps','B','D']);writer.writerows(traces)
    events=[int(x) for x in re.findall(r'ROUTE event=(\d+)',p.stderr)]
    # The strict first-stage geometry and marker order are evaluated separately
    # from the post-red phase. No pose is passed back into either controller.
    red=next((s for s in stages if s['stage']=='red1_detected'),None)
    line=(base==[0,0,0]).all(2)|(base==[21,112,184]).all(2)
    dt=distance_transform_edt(~line)
    tr=np.array(traces,dtype=float)
    front=tr[tr[:,0]<=red['time_us']] if red and len(tr) else tr
    maxline=0.;hits=0;lap=0.;ordered_error=None;optical_coverage=None
    if len(front):
        xy=np.rint(front[:,1:3]).astype(int);mx=np.clip(xy[:,0],0,dt.shape[1]-1);my=np.clip(xy[:,1],0,dt.shape[0]-1)
        maxline=float(dt[my,mx].max())
        ref=refs[name];angles=np.radians(ref[:,2])
        path=ref[:,:2]-np.stack([np.cos(angles),np.sin(angles)],1)*forward/4
        cursor=0;errs=[]
        for point in front[:,1:3]:
            ds=((path[cursor:cursor+101]-point)**2).sum(1);i=int(ds.argmin());cursor+=i;errs.append(math.sqrt(ds[i]))
        ordered_error=max(errs)
        sensors=front[:,1:3]+np.stack([np.cos(front[:,3]),-np.sin(front[:,3])],1)*forward/4
        markers=[v['point_px'] for v in items if 'number'in v]; cursor=0
        for m in markers:
            ix=np.flatnonzero(((sensors[cursor:]-m)**2).sum(1)<=144)
            if not len(ix):break
            cursor+=int(ix[0])+1;hits+=1
        # Red candidate recorded on the exact triggering cycle, rather than only at 10 Hz.
        if red and hits==8:
            pxy=np.array([red["x"],red["y"]])+forward/4*np.array([math.cos(red["heading"]),-math.sin(red["heading"])])
            if np.linalg.norm(pxy-np.array(markers[-1]))<=12:hits+=1
        # Additional optical coverage metric (not an official scoring rule):
        # distance from each lens centre to nearest visible marking, compared
        # with each sensor's assumed main 4-sigma half width. Gaussian tails
        # are not a hard detection boundary.
        marking=line|(base==[217,56,53]).all(2)
        mark_dist=distance_transform_edt(~marking)*4.
        distances=[]
        for lat in (spacing_mm/2,-spacing_mm/2):
            lx=front[:,1]+(forward*np.cos(front[:,3])-lat*np.sin(front[:,3]))/4
            ly=front[:,2]-(forward*np.sin(front[:,3])+lat*np.cos(front[:,3]))/4
            distances.append(map_coordinates(mark_dist,[ly,lx],order=1,mode='constant',cval=1000))
        lens_d=np.asarray(distances)
        half_width=np.array([2*float(params.get('HOST_SENSOR_SIGMA_B_MM',footprint_mm/4)),2*float(params.get('HOST_SENSOR_SIGMA_D_MM',footprint_mm/4))])
        moving=np.abs(front[:,4])+np.abs(front[:,5])>10
        bad=moving&np.all(lens_d>half_width[:,None],axis=0)
        ix_bad=np.flatnonzero(bad)
        sample_s=float(params.get('HOST_TRACE_INTERVAL_US',100000))*1e-6
        bad_runs=[z for z in np.split(ix_bad,np.flatnonzero(np.diff(ix_bad)>1)+1) if len(z)]
        max_bad=max(((front[g[-1],0]-front[g[0],0])*1e-6+sample_s for g in bad_runs),default=0.)
        optical_coverage=dict(max_nearest_lens_to_mark_mm=float(np.max(np.min(lens_d[:,moving],axis=0))) if np.any(moving) else None,
            longest_both_outside_main_footprint_s=float(max_bad),both_outside_moving_fraction=float(np.sum(bad)/max(1,np.sum(moving))),
            assessment_only=True,assumed_half_width_mm=half_width.tolist(),sample_interval_s=sample_s)
        center=(np.array(markers[4])+markers[5])*.5
        r=np.linalg.norm(front[:,1:3]-center,axis=1);ix=np.flatnonzero((r>=35)&(r<=85))
        for seg in np.split(ix,np.flatnonzero(np.diff(ix)>1)+1):
            if len(seg)<6:continue
            z=np.unwrap(np.arctan2(front[seg,2]-center[1],front[seg,1]-center[0]))
            lap=max(lap,abs(z[-1]-z[0])/2/math.pi)
    crossings=[int(v) for v in re.findall(r'ROUTE crossing_confirmed event=(\d+)',p.stderr)]
    tone_start=[int(v) for v in re.findall(r'HOST TONE start_us=(\d+)',p.stderr)]
    tone_stop=[int(v) for v in re.findall(r'HOST TONE stop_us=(\d+)',p.stderr)]
    sound_ok=len(tone_start)==len(tone_stop)==6 and all(0<=b-a<=90000 for a,b in zip(tone_start,tone_stop)) and crossings==[1,2,5,6,7,8]
    failure=bool(re.search(r'ROUTE crossing failed;|ROUTE distance switch failed;|BOUNDARY recovery limit',p.stderr))
    front_ok=bool(red and events==list(range(1,9)) and hits==9 and .75<=lap<=1.35 and maxline<=6
                  and ordered_error is not None and ordered_error<=12 and sound_ok and not failure)
    # Same provisional outer white-area geometry and robot footprint as the
    # post-only model, evaluated on every 10 Hz sample from the real handoff.
    rx,ry=geo[route]['red'];side=1 if route=='L' else -1
    scale=json.loads((HERE/'post-line-trace-course.json').read_text())['coordinate_system']['nominal_mm_per_px']*model.grid_scale
    def inside(px,py):
        u=side*(px-rx)*4;v=(ry-py)*4
        return not (u<-30*scale or u>361*scale or v>(235-18)*scale or (u>=30*scale and v<-(280-235)*scale))
    outside=None
    if red and len(tr):
        for z in tr[tr[:,0]>=red['time_us']]:
            if not all(inside(x,y) for x,y in footprint(z[1],z[2],z[3],forward,spacing_mm,model.front_extra_mm)):
                outside=dict(time_us=int(z[0]),x=float(z[1]),y=float(z[2]));break
    # Independent truth-side verification of all seven accepted crossings.
    # Compare centre-of-sensors after braking to expected distinct grid line.
    # This position is AFTER stripe exit/braking, so allow a 45 mm window;
    # cannot be confused with adjacent lines at ~271 mm pitch.
    accepted=[];gx=sorted(geo[route]["xs"],reverse=route=="R");gy=sorted(geo[route]["ys"],reverse=True)[1:]  # starts inside bottom row
    for st in stages:
        if st["stage"]!="cross_accepted":continue
        h=st["heading"];sensor_x=st["x"]+forward*math.cos(h)/4;sensor_y=st["y"]-forward*math.sin(h)/4
        is_x=st["y_count"]==0;idx=(st["x_count"] if is_x else st["y_count"])-1
        seq=gx if is_x else gy;pos=sensor_x if is_x else sensor_y
        err=4*abs(pos-seq[idx]) if 0<=idx<len(seq) else None
        ideal=(0 if route=="L" else math.pi) if is_x else math.pi/2
        yaw_err=abs(math.degrees(math.remainder(h-ideal,2*math.pi)))
        accepted.append(dict(axis="x" if is_x else "y",idx=idx+1,line_offset_after_stop_mm=err,heading_error_deg=yaw_err,
                             nearest_correct=bool(err is not None and err<=45 and int(np.argmin(np.abs(np.array(seq)-pos)))==idx)))
    cross_truth_ok=(len(accepted)==7 and [(v["axis"],v["idx"]) for v in accepted]==
                    [("x",i) for i in range(1,5)]+[("y",i) for i in range(1,4)] and all(v["nearest_correct"] for v in accepted))
    margin=None;success=False
    if res:
        a,b,c,d=geo[route]['bounds']
        margin=4*min(min(x-a,c-x,y-b,d-y) for x,y in footprint(res['x'],res['y'],res['heading'],forward,spacing_mm,model.front_extra_mm))
        success=bool(front_ok and res['music'] and res['nx']==4 and res['ny']==3 and margin>=0 and outside is None and res['time']<=240 and cross_truth_ok)
    # Keep historical navigation success separate from additional physical
    # contact constraints. Grid cup contact is a conservative audit failure,
    # not a claim about competition scoring or real cup radius.
    navigation_success=success
    contact=re.search(r"HOST CUP_CONTACT index=0 t_us=(\d+)",p.stderr)
    red_first_contact_us=int(contact[1]) if contact else None
    red_contact_offset_ms=(red_first_contact_us-red['time_us'])/1000 if red and contact else None
    red_touch_by_detection=(red_contact_offset_ms<=0 if red_contact_offset_ms is not None else None)
    red_touch_ok='HOST_RED_CUP_RADIUS_MM' not in params or ('red' in cups and cups['red']['contact_steps']>0)
    grid_clear='HOST_GRID_CUP_RADIUS_MM' not in params or ('grid' in cups and cups['grid']['contact_steps']==0)
    success=bool(navigation_success and red_touch_ok and grid_clear)
    row=dict(case_key=key,route=route,footprint_mm=footprint_mm,spacing_mm=spacing_mm,forward=forward,controller_forward=controller,disturbance=disturbance,
             first_ok=front_ok,events=events,markers=hits,lap=lap,max_line_mm=maxline*4,ordered_mm=None if ordered_error is None else ordered_error*4,sound_ok=sound_ok,red=red,
             result=res,success=success,navigation_success=navigation_success,red_touch_ok=red_touch_ok,red_touch_by_detection=red_touch_by_detection,red_contact_offset_ms=red_contact_offset_ms,grid_cup_clear=grid_clear,cups=cups,optical_coverage=optical_coverage,sensor_audit=sensor_audit,model=asdict(model),policy=policy,front_policy=front_policy,parameters=params,goal_margin_mm=margin,post_outline_outside=outside,cross_truth_ok=cross_truth_ok,accepted_crossings=accepted,odometry=odom,cup_proxy_triggered="HOST CUP_PROXY" in p.stderr,stages=stages,host_returncode=p.returncode)
    (out/(key+'.json')).write_text(json.dumps(row,indent=2))
    print(key,"front",front_ok,"events",events,"result",res and res['reason'],"counts",res and (res['nx'],res['ny']),
          "success",success,"margin",margin,flush=True)
    return row

def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--app',type=Path,default=DEFAULT_APP)
    a.add_argument('--post',type=Path,default=DEFAULT_POST);a.add_argument('--output',type=Path,required=True)
    a.add_argument('--forward',type=float,nargs='+',default=[80]);a.add_argument('--controller-forward',type=float)
    a.add_argument('--routes',choices=['L','R'],nargs='+',default=['L','R']);a.add_argument('--compound',action='store_true')
    a.add_argument('--policy',type=int,choices=range(10),default=9,
                   help="0 original; 1 stationary gyro bias; 2 plus front tangent; 3 plus bounded first-line recovery; 4 robust stop and remeasure; 5 peak-time yaw anchor; 6 55/24 mm/s transit/measurement; 7 inward reverse trace and later-line recovery; 8 color-entry directional retry; 9 pitch-bounded larger color avoidance")
    a.add_argument('--front-policy',type=int,choices=range(118),default=0,help='0: current ported firmware, without patching; historical policies require the historical commit')
    a.add_argument('--require-all',action='store_true',help='exit nonzero if any full-course validation fails')
    a.add_argument('--disturbances',nargs='+',choices=['nominal','compound','inverse','postlight','real_a','real_b','real_c','real_d','real_e','real_f','real_g','real_h','real_i','real_j','real_k','real_l','real_m','real_n','real_o','real_p','real_q','real_r','real_s','real_t','real_u','real_v','real_w','real_x'],
                   help="explicit scenario list; overrides --compound")
    a.add_argument('--footprint-mm',type=float,nargs='+',default=[SENSOR_FOOTPRINT_MM],help='central 4-sigma optical width at reference height; sweep 12 14 16')
    a.add_argument('--spacing-mm',type=float,nargs='+',default=[SENSOR_SPACING_MM],help='true lens centre spacing; controller still uses nominal 24')
    a.add_argument('--solid-red',action='store_true',help='explicitly test alternative red filling from earlier bonus model')
    a.add_argument('--model-profile',choices=['legacy','enhanced'],default='legacy',help='enhanced: opt-in combined plant-only uncertainty model')
    a.add_argument('--optical-factor',type=int,choices=[1,2,4],default=1,help='1 legacy 4 mm, 2 refined 2 mm, 4 refined 1 mm optical surface')
    a.add_argument('--area-surface',action='store_true',help='pixel-area coverage instead of point-sampled optical surface')
    a.add_argument('--event-sensor',action='store_true',help='independent sample-and-delivery clocks (not read-triggered)')
    a.add_argument('--sensor-phase',type=int,default=0,help='independent fixed phase combination 0..15')
    a.add_argument('--motor-stress',action='store_true',help='hypothetical slew/breakaway/turn scrub sensitivity')
    a.add_argument('--read-cost-us',type=int,help='hypothetical per-colour read time')
    a.add_argument('--extra-cycle-us',type=int,default=0,help='hypothetical extra CPU/log overhead per post cycle')
    a.add_argument('--optical-surround',type=float,help='alternative PSF surround strength; 0 = Gaussian only')
    a.add_argument('--color-mix',type=float,default=0.,help='alternative chromatic crosstalk; neutral reflectance unchanged')
    a.add_argument('--grid-scale',type=float,default=1.,help='true grid scale only; controller pitch unchanged')
    a.add_argument('--line-width-mm',type=float,default=20.,help='hypothetical black stripe width, rasterized at 4 mm/pixel')
    a.add_argument('--motor-deadband-dps',type=float,help='hypothetical shaft-speed deadband')
    a.add_argument('--red-cup-radius-mm',type=float,help='movable red cup proxy radius, 0 disables')
    a.add_argument('--grid-cup-radius-mm',type=float,help='movable grid obstacle radius, 0 disables')
    a.add_argument('--mirror-grid-cup',action='store_true',help='unconfirmed L-grid cup mirrored sensitivity case only')
    a.add_argument('--no-tangent',action='store_true',help='disable host-only measured tangent handoff')
    a.add_argument('--front-extra-mm',type=float,default=0.,help='hypothetical extra body front overhang beyond provisional outline; sensor location unchanged')
    from field_profiles import PROFILES
    from field_candidate import VARIANTS
    a.add_argument("--field-profile",choices=PROFILES,default="off")
    from branch_v6 import VARIANTS as BVAR
    from lap_v7 import VARIANTS as LVAR
    from yaw_v8 import VARIANTS as YVAR
    from landmark_v8 import VARIANTS as AVAR
    from gain_v8 import VARIANTS as GAINVAR
    a.add_argument("--candidate-front",choices=[*VARIANTS,*BVAR,*LVAR,*YVAR,*AVAR,*GAINVAR,"baseline","gate","front-a","front-b","front-c","front-d","front-e","front-f","front-g","front-h","front-i","front-j","front-k","front-l","front-m","front-n","front-o","front-p","front-q","front-s","front-t","front-u","front-v","front-w","front-x","front-y"],default="baseline")
    from grid_v6 import VARIANTS as GVAR
    from grid_v9 import VARIANTS as G9VAR
    a.add_argument("--candidate-post",choices=[*GVAR,*G9VAR,"baseline","post-a","post-b","post-c","post-d","post-e","post-f","post-g","post-h","post-i","post-j","post-k","post-l","post-m","post-n"],default="baseline")
    a.add_argument("--controller-profile",choices=["firmware","stability-v3"],default="firmware",help="stability-v3: opt-in simulation-only front-u/post-n candidate; firmware default keeps current actual C")
    args=a.parse_args()
    if args.controller_profile=="stability-v3":
        if args.candidate_front!="baseline" or args.candidate_post!="baseline":a.error("use controller-profile OR individual candidates")
        args.candidate_front,args.candidate_post="front-u","post-n"
    if args.front_policy!=0 or args.policy!=9:a.error('current ported firmware requires --front-policy 0 --policy 9; use historical commit for other policies')
    if any(not 8<=x<=24 for x in args.footprint_mm) or any(not 20<=x<=28 for x in args.spacing_mm):a.error('invalid footprint or spacing')
    if not .9<=args.grid_scale<=1.1 or not 12<=args.line_width_mm<=28:a.error('invalid grid scale or line width')
    if args.motor_deadband_dps is not None and not 0<=args.motor_deadband_dps<=50:a.error('invalid motor deadband')
    if any(x is not None and not 0<=x<=60 for x in [args.red_cup_radius_mm,args.grid_cup_radius_mm]):a.error('invalid cup radius')
    if not 0<=args.front_extra_mm<=30:a.error('invalid extra overhang')
    model=Model(args.model_profile,args.grid_scale,args.line_width_mm,args.motor_deadband_dps,args.red_cup_radius_mm,args.grid_cup_radius_mm,args.mirror_grid_cup,args.no_tangent,args.front_extra_mm,args.optical_factor,args.event_sensor,args.sensor_phase,args.motor_stress,args.read_cost_us,args.extra_cycle_us,args.optical_surround,args.color_mix,args.area_surface,args.field_profile)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if args.area_surface and args.optical_factor==1:a.error('area surface requires factor 2 or 4')
    if args.event_sensor and args.model_profile!='enhanced':a.error('event sensor requires enhanced timing parameters')
    if not 0<=args.sensor_phase<=15:a.error('phase range 0..15')
    if args.read_cost_us is not None and not 0<=args.read_cost_us<=20000:a.error('read cost range')
    if not 0<=args.extra_cycle_us<=20000:a.error('extra cycle range')
    if args.optical_surround is not None and not 0<=args.optical_surround<=.7:a.error('surround range')
    if not 0<=args.color_mix<=.4:a.error('color mix range')
    base,geo,wp=raster(out,args.solid_red,model);refs=reference_paths(out);rows=[]
    if model.optical_factor>1:
        from fidelity_v4 import refine_optical_surface
        refine_optical_surface(base,geo,HERE/'post-line-trace-course.json',out,model.optical_factor,model.line_width_mm,args.solid_red,model.area_surface)
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_host(args.app.resolve(),args.post.resolve(),Path(tmp),args.front_policy,args.candidate_front,args.candidate_post)
        for forward in args.forward:
            for route in args.routes:
                for dist in (args.disturbances or (['nominal','compound'] if args.compound else ['nominal'])):
                    for spot in args.footprint_mm:
                        for spacing in args.spacing_mm:
                            rows.append(run(exe,out,base,geo,wp,refs,route,forward,args.controller_forward or forward,dist,args.policy,args.front_policy,spot,spacing,model))
    (out/'summary.json').write_text(json.dumps(dict(sensor_model=dict(body_mm=SENSOR_BODY_MM,reference_height_mm=SENSOR_REFERENCE_HEIGHT_MM,sample_hz=SENSOR_SAMPLE_HZ,nominal_footprint_mm=SENSOR_FOOTPRINT_MM,range_mm=SENSOR_FOOTPRINT_RANGE_MM,nominal_spacing_mm=SENSOR_SPACING_MM),model=asdict(model),candidate_front=args.candidate_front,candidate_post=args.candidate_post,solid_red=args.solid_red,policy=args.policy,front_policy=args.front_policy,geometry=geo,cases=rows),indent=2))
    if args.require_all and not all(r['success'] for r in rows):raise SystemExit(1)

if __name__=='__main__':main()
