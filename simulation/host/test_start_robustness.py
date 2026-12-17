"""Initial placement grid and compound tolerance checks. Strict route, no shortcuts.
Offsets in this script are relative to corrected R nominal (+28 historical).
"""
import argparse,json,statistics,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import check_lr_competition as harness
import test_temporal_distance_control as trial
from check_route_imu import prepare_headers
import test_calibrated_sensor_model as sens

# Initial launch speed cap only; no blind turn, forced crossing, or route
# counter changes. Keep the ordinary recovery and line-following active.
LAUNCH={'launch110':(110,120,False),'launch140':(140,120,False),
        'launch110_gate':(110,120,True),'launch140_gate':(140,120,True),
        'launch_heading':(140,120,True),'launch_heading_strong':(140,120,True)}
REF={'ref_baseline':('baseline',250,900,0.30),'ref_temporal':('temporal025',250,900,0.30),
     'ref_temporal_late':('temporal025',350,1200,0.40),
     'ref_temporal_safe':('temporal025',250,900,0.30)}
for k in LAUNCH:trial.base.CONFIGS[k]=trial.base.CONFIGS['temporal025']
for k,(b,*_) in REF.items():trial.base.CONFIGS[k]=trial.base.CONFIGS[b]
previous_patch=trial.base.patched
def launch_patch(src,config):
    if config in REF:
        b,lo,hi,tau=REF[config]
        src=previous_patch(src,b)
        expression=f'route_corner.reference_deg+correction*dt/({tau:.2f}f+dt)'
        if config=='ref_temporal_safe': expression=f'clamp_float({expression},-18.0f,18.0f)'
        # Retain continuous yaw unwrapping and original corner thresholds.
        # Reference must follow the straight line *after* launch alignment,
        # never the true host start heading. Slow updates only from the
        # expected edge, steady measured yaw and an early straight window.
        src=trial.base.change(src,'                if (corners_before == 0U && route_corner.initial_count == 1U)',f'''                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==0U && !route_corner.turning &&
                   odometry.distance_mm>={lo}.0f && odometry.distance_mm<={hi}.0f &&
                   fabsf(route_yaw_rate)<5.0f && fabsf(odometry.curvature_per_m)<0.6f &&
                   !blue_left && !blue_right && correct_boundary(
                       classify_line_state(normalized_left,normalized_right),active_right_boundary)){{
                    float correction=clamp_float(route_corner.continuous_deg-
                        route_corner.reference_deg,-18.0f,18.0f);
                    route_corner.reference_deg={expression};
                }}
                if (corners_before == 0U && route_corner.initial_count == 1U)''')
        return src
    if config not in LAUNCH:return previous_patch(src,config)
    src=previous_patch(src,'temporal025')
    speed,dist,gated=LAUNCH[config]
    if config.startswith('launch_heading'):
        gain=0.8 if config=='launch_heading' else 1.6
        src=trial.base.change(src,'            if(temporal.tracking)++temporal_tracking;',f'''            /* Start-only local tangent feedback. Accept only a compact
             * set of heading hypotheses with consistent offset evidence. */
            if(odometry.distance_mm<160.0f && now_hrt-run_start_hrt<3000000U &&
               temporal.valid && temporal.heading_hi-temporal.heading_lo<=6.0f){{
                float h=(temporal.heading_hi+temporal.heading_lo)*0.5f;
                error+=clamp_float(h*{gain:.1f}f,-10.0f,10.0f)*LINE_STEERING_POLARITY;
            }}
            if(temporal.tracking)++temporal_tracking;''')
    src=trial.base.change(src,'    unsigned dist_near_ticks=0;',
        '    unsigned launch_stable_ticks=0;\n    bool launch_done=false;\n    unsigned dist_near_ticks=0;')
    src=trial.base.change(src,'                run_start_hrt = now_hrt;',
        '                run_start_hrt = now_hrt;\n                launch_stable_ticks=0; launch_done=false;')
    src=trial.base.change(src,'        float steering_limit = MAX_STEERING;',f'''        /* Experimental start-only acceleration envelope. No position
         * estimate from simulator; only encoder travel and sensor validity.
         * Stop applying after the first {dist} mm or 3 seconds. */
        if(route_enabled && !launch_done){{
            if(odometry.distance_mm>={dist}.0f || now_hrt-run_start_hrt>=3000000U)
                launch_done=true;
            else {{
                bool stable=matched && !recovery && !opposite &&
                    !transition_uncertain && !both_dark_uncertain &&
                    fabsf(error)<8.0f && fabsf(odometry.encoder_yaw_rate_deg_s)<12.0f;
                if(stable){{if(launch_stable_ticks<80U)++launch_stable_ticks;}}
                else launch_stable_ticks=0U;
                if({int(gated)} && launch_stable_ticks>=80U)launch_done=true;
                if(!launch_done){{
                    float ramp=clamp_float(odometry.distance_mm/{dist}.0f,0,1);
                    int32_t cap={speed}+(int32_t)(ramp*(BASE_SPEED_STRAIGHT-{speed}));
                    if(base_speed>cap)base_speed=cap;
                }}
            }}
        }}
        float steering_limit = MAX_STEERING;''')
    return src
trial.base.patched=launch_patch

def cases(mode):
    if mode=='isolate':
        return [(label,0,0,0,p,extra) for label,d,h,f,p,extra in cases('holdout')]
    if mode=='grid':
        return [(f'd{d:+}_h{h:+}',d,h,0,sens.DEFAULT,{})
                for d in range(-16,17,4) for h in (-8,-4,0,4,8)]
    if mode=='tune':
        return [(f'd{d:+}_h{h:+}',d,h,0,sens.DEFAULT,{})
                for d in (-16,-12,-8,0,8,12,16) for h in (-8,0,8)]
    if mode=='mixed_verify':
        return [(f'mixed{i}_{j}',d,h,f,p,{
            'HOST_OPTICAL_SIGMA_MM':str((3.1,3.9,4.1)[(i+j)%3]),
            'HOST_SENSOR_CENTER_SPACING_MM':str((23,24,25)[(2*i+j)%3]),
            'HOST_SENSOR_FORWARD_MM':str((33,35,37)[(i+2*j)%3]),
            'HOST_WHEEL_SCALE_L':str((.993,1,1.007)[(i+j)%3]),
            'HOST_WHEEL_SCALE_R':str((1.007,1,.993)[(i+j)%3]),
            'HOST_MOTOR_TAU':str((.102,.11,.12)[(i+2*j)%3]),
            'HOST_GYRO_DRIFT_DPS':str((-.25,0,.25)[(2*i+j)%3])})
            for i,p in enumerate(sens.PROFILES)
            for j,(d,h,f) in enumerate([(-8,6,-6),(5,-6,-5),(8,4,0),(-6,-4,0)])]
    if mode=='verify':
        # Fresh combinations, narrower pose perturbations and all historical
        # measured calibration endpoints. Optical variation independent of pose.
        return [(f'verify{i}_{j}',d,h,f,p,{
                 'HOST_OPTICAL_SIGMA_MM':str((3.0,3.8,4.0)[(i+j)%3]),
                 'HOST_GYRO_DRIFT_DPS':str((-.2,0,.2)[(2*i+j)%3]),
                 'HOST_MOTOR_TAU':str((.10,.11,.12)[(i+j)%3])})
                for i,p in enumerate(sens.PROFILES)
                for j,(d,h,f) in enumerate([(-8,-5,-5),(-8,5,0),(-4,7,-5),
                                             (4,-7,0),(8,-5,-5),(8,5,0)])]
    # Independent predeclared cases combining errors. No forward advancement:
    # placement tolerance does not change the legal start position.
    items=[]
    for i,p in enumerate(sens.PROFILES):
        for j,(d,h,f) in enumerate([(-10,-6,-8),(-6,7,-12),(3,-5,0),
                                     (7,6,-8),(10,-7,0),(-13,3,0),(13,-3,-8)]):
            sig=(2.8,3.5,4.2)[(i+j)%3]
            opts={'HOST_OPTICAL_SIGMA_MM':str(sig),
                  'HOST_SENSOR_CENTER_SPACING_MM':str((22,24,26)[(i+2*j)%3]),
                  'HOST_SENSOR_FORWARD_MM':str((32,35,38)[(2*i+j)%3]),
                  'HOST_WHEEL_SCALE_L':str((.99,1,1.01)[(i+j)%3]),
                  'HOST_WHEEL_SCALE_R':str((1.01,1,.99)[(i+j)%3]),
                  'HOST_MOTOR_TAU':str((.095,.11,.125)[(i+2*j)%3]),
                  'HOST_GYRO_DRIFT_DPS':str((-.3,0,.3)[(i+j)%3])}
            items.append((f'compound{i}_{j}',d,h,f,p,opts))
    return items

def main():
    a=argparse.ArgumentParser()
    a.add_argument('--app',type=Path,required=True);a.add_argument('--output',type=Path,required=True)
    a.add_argument('--mode',choices=['grid','tune','holdout','verify','isolate','mixed_verify'],default='grid')
    a.add_argument('--configs',nargs='+',default=['baseline','temporal025'])
    a.add_argument('--routes',nargs='+',default=['right_route'])
    a.add_argument('--workers',type=int,default=8)
    a=a.parse_args();a.output.parent.mkdir(parents=True,exist_ok=True)
    tests=cases(a.mode);results=[]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);prepare_headers(w);harness.prepare_rasters(w)
        exes={(c,p):trial.base.compile_app(a.app.resolve(),w,c,p) for c in a.configs for p in sorted({x[4] for x in tests})}
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            fs={}
            for c in a.configs:
                for route in a.routes:
                    center=28 if route=='right_route' else 0
                    for label,d,h,f,p,extra in tests:
                        env={**sens.env(p,3.5,.2),**extra,'HOST_START_LATERAL_MM':str(center+d),'HOST_START_HEADING_DEG':str(h),'HOST_START_FORWARD_MM':str(f)}
                        fs[pool.submit(harness.run,exes[c,p],'width20',route,label,env)]=(c,route,label,d,h,f,p,extra)
            for i,future in enumerate(as_completed(fs),1):
                c,route,label,d,h,f,p,extra=fs[future]
                results.append(dict(config=c,route=route,label=label,offset_mm=d,heading_deg=h,forward_mm=f,profile=p,perturbation=extra,**future.result()))
                if i%20==0:print('PROGRESS',i,len(fs),flush=True)
    results.sort(key=lambda z:(z['config'],z['route'],z['label']))
    a.output.write_text(json.dumps({'mode':a.mode,'results':results},indent=2))
    for c in a.configs:
        for route in a.routes:
            v=[x for x in results if x['config']==c and x['route']==route]
            ok=[x for x in v if x['ok']]
            print(c,route,len(ok),len(v),'median',statistics.median(x['time'] for x in ok) if ok else None,
                  'first3sec median max yaw',statistics.median(x['startup']['max_heading_deg'] for x in v),
                  'pre_event1 recoveries',sum(x['startup']['pre_event1_recoveries'] for x in v),
                  'failed',[(x['label'],x['reason'],x['events'],x['hits']) for x in v if not x['ok']],flush=True)
if __name__=='__main__':main()
