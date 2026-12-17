"""Temp-copy firmware experiment with ambiguity-aware spatial observation.
No main firmware changes. Uses identical strict competition harness for A/B.
"""
import argparse,json,re,statistics,subprocess,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import check_lr_competition as harness
import test_calibrated_sensor_model as sens
from check_route_imu import prepare_headers
HOST=Path(__file__).resolve().parent
CONFIGS={
 'baseline':(0,0,0),
 'observe':(0,0,1),
 'blend025':(.25,0,1),
 'blend050':(.5,0,1),
 'blend025_speed20':(.25,20,1),
 'observe_speed20':(0,20,1),
 'observe_speed40':(0,40,1),
 'blend050_speed40':(.5,40,1),
 'ensemble025_speed20':(.25,20,2),
 'ensemble050_speed40':(.5,40,2),
}
OFFSETS={'nominal':{},'lm4':{'HOST_START_LATERAL_MM':'-4'},'lp4':{'HOST_START_LATERAL_MM':'4'},'hm3':{'HOST_START_HEADING_DEG':'-3'},'hp3':{'HOST_START_HEADING_DEG':'3'}}
def change(s,old,new):
    assert s.count(old)==1,old
    return s.replace(old,new)
def patched(src,config):
    mix,extra,enabled=CONFIGS[config]
    if not enabled:return src
    observer='route_distance_observe_ensemble' if enabled==2 else 'route_distance_observe'
    header='route_distance_observer_ensemble.h' if enabled==2 else 'route_distance_observer.h'
    src=change(src,'#include "route_field_feedback.h"',f'#include "route_field_feedback.h"\n#include "{header}"')
    src=change(src,'    float integral = 0.0f;','''    unsigned dist_eligible=0,dist_valid=0,dist_near=0,dist_applied=0,dist_boost=0;
    unsigned dist_near_ticks=0;
    float dist_extra=0.0f;
    float integral = 0.0f;''')
    src=change(src,'        if (!recovery && loss_confirm_ticks >= LINE_LOSS_CONFIRM_TICKS) {',f'''        /* Experimental distance observer: never override crossing/colour,
         * lost-line, junction and recovery behaviours. */
        const bool dist_gate=route_enabled && !recovery && !opposite &&
           !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
           !blue_left && !blue_right && !blue_assist_active &&
           route_cross.status!=EDGE_CROSSING && !route_settling && !route_partial &&
           fabsf(odometry.curvature_per_m)<0.9f &&
           fabsf(odometry.encoder_yaw_rate_deg_s)<16.0f;
        route_distance_observation_t spatial={{0}};
        if(dist_gate){{
            ++dist_eligible;
            spatial={observer}(normalized_left,normalized_right,active_right_boundary);
            if(spatial.valid)++dist_valid;
            if(spatial.near_edge)++dist_near;
            if(spatial.valid && {mix:.3f}f>0.0f){{
                const float target=active_right_boundary?-12.0f:12.0f;
                float spatial_error=4.0f*(spatial.center_mm-target)*LINE_STEERING_POLARITY;
                error+= {mix:.3f}f*clamp_float(spatial_error-error,-16.0f,16.0f);
                ++dist_applied;
                if(matched)last_reliable_error=error;
            }}
        }}
        if (!recovery && loss_confirm_ticks >= LINE_LOSS_CONFIRM_TICKS) {{''')
    src=change(src,'        left_speed += added_speed; right_speed += added_speed;',f'''        left_speed += added_speed; right_speed += added_speed;
        /* Additional common speed only within conservative straight windows
         * with verified spatial bounds and existing low-turn conditions.
         * 20 ticks hysteresis; immediately remove boost on lost evidence. */
        bool dist_window=false;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){{
            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f &&
               odometry.distance_mm<=1350.0f) dist_window=true;
            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>=280.0f &&
               odometry.distance_mm-first_corner_mm<=650.0f) dist_window=true;
        }}
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>=500.0f &&
           odometry.distance_mm-final_corner_mm<=800.0f) dist_window=true;
        bool dist_speed_ok=dist_gate && spatial.near_edge && matched && dist_window &&
            !recovery && recovery_resume_hrt==0U && base_speed>=150 &&
            abs_error<12.0f && fabsf(steering)<30.0f &&
            fabsf(derivative_filtered)<200.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<10.0f;
        if(dist_speed_ok){{if(dist_near_ticks<20U)++dist_near_ticks;}}
        else dist_near_ticks=0U;
        if(dist_near_ticks>=20U && {extra:.1f}f>0.0f)
          dist_extra=fminf({extra:.1f}f,dist_extra+100.0f*dt);
        else dist_extra=0.0f;
        int32_t spatial_add=(int32_t)(dist_extra+0.5f);
        /* Preserve the pre-existing route boost envelope (225+180 dps). */
        int32_t headroom=MAX_WHEEL_SPEED+180-(left_speed>right_speed?left_speed:right_speed);
        spatial_add=clamp_int32(spatial_add,0,headroom>0?headroom:0);
        if(spatial_add>0)++dist_boost;
        left_speed+=spatial_add;right_speed+=spatial_add;''')
    src=change(src,"    hub_display_char('M');\n    syslog(LOG_NOTICE,","""    syslog(LOG_NOTICE,"DIST observer eligible=%u valid=%u near=%u applied=%u boost=%u",
      dist_eligible,dist_valid,dist_near,dist_applied,dist_boost);
    hub_display_char('M');
    syslog(LOG_NOTICE,""")
    return src
def compile_app(app,work,config,profile):
    d=work/(config+'_'+profile);d.mkdir()
    src=patched((app/'PID_Line_Tracer_V2_G_Field.c').read_text(),config)
    for port,side in [('B','left'),('D','right')]:
        for c in ('white','black'):
            v=sens.PROFILES[profile][port][c]
            src,n=re.subn(rf'(\.{c}_{side}\s*=\s*)[\d.]+f',lambda m:m[1]+f'{v:.1f}f',src,count=1);assert n==1
    (d/'firmware.c').write_text(src)
    obj=d/'fw.o';exe=d/'host'
    subprocess.run(['cc','-O2','-std=c11','-Werror=implicit-function-declaration','-I',str(work),'-I',str(HOST),'-I',str(app),'-c',str(d/'firmware.c'),'-o',str(obj)],check=True)
    subprocess.run(['cc','-O2','-std=c11','-I',str(HOST),str(HOST/'host_spike_lr_optical.c'),str(obj),'-lm','-o',str(exe)],check=True)
    return exe
def main():
    p=argparse.ArgumentParser();p.add_argument('--app',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--mode',choices=['screen','validate','holdout'],default='screen');p.add_argument('--configs',nargs='+',default=list(CONFIGS));p.add_argument('--workers',type=int,default=7)
    a=p.parse_args();out=a.output;out.parent.mkdir(parents=True,exist_ok=True);app=a.app.resolve()
    profiles=list(sens.PROFILES) if a.mode=='validate' else [sens.DEFAULT]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);prepare_headers(w);harness.prepare_rasters(w)
        exes={(c,p):compile_app(app,w,c,p) for c in a.configs for p in profiles}
        tasks=[]
        for c,p in exes:
            for r in harness.WP:
                if a.mode=='holdout':
                    for label,offset in {
                        'sigma3_lm2':{'HOST_OPTICAL_SIGMA_MM':'3.0','HOST_START_LATERAL_MM':'-2'},
                        'sigma4_hp2':{'HOST_OPTICAL_SIGMA_MM':'4.0','HOST_START_HEADING_DEG':'2'},
                        'spacing22':{'HOST_SENSOR_CENTER_SPACING_MM':'22'},
                        'spacing26':{'HOST_SENSOR_CENTER_SPACING_MM':'26'},
                        'forward32':{'HOST_SENSOR_FORWARD_MM':'32'},
                        'forward38':{'HOST_SENSOR_FORWARD_MM':'38'},
                        'rgb_gain_m3':{'HOST_RGB_GAIN':'0.97'},
                        'rgb_gain_p3':{'HOST_RGB_GAIN':'1.03'},
                        'heading4':{'HOST_START_HEADING_DEG':'4'},
                        'heading_m4':{'HOST_START_HEADING_DEG':'-4'},
                        'gyro_drift':{'HOST_GYRO_DRIFT_DPS':'0.3'},
                        'gyro_drift_rev':{'HOST_GYRO_DRIFT_DPS':'-0.3'},
                    }.items():
                        tasks.append((c,p,r,label,{**sens.env(p,3.5,.2),**offset}))
                    continue
                for label,offset in OFFSETS.items():
                    tasks.append((c,p,r,label,{**sens.env(p,3.5,.2),**offset}))
                if a.mode=='validate' and p==sens.DEFAULT:
                    for sig in (2.5,4.5):
                        for label,offset in OFFSETS.items():
                            tasks.append((c,p,r,f'sigma{sig}_{label}',{**sens.env(p,sig,.2),**offset}))
                    for label,offset in OFFSETS.items():
                        tasks.append((c,p,r,'box_'+label,{**sens.env(p,3.5,0,0),**offset}))
                    for label,offset in {
                        'm6p4':{'HOST_START_LATERAL_MM':'-6','HOST_START_HEADING_DEG':'4'},
                        'p6m4':{'HOST_START_LATERAL_MM':'6','HOST_START_HEADING_DEG':'-4'},
                        'wheel_skew':{'HOST_WHEEL_SCALE_L':'0.99','HOST_WHEEL_SCALE_R':'1.01'},
                        'wheel_skew_rev':{'HOST_WHEEL_SCALE_L':'1.01','HOST_WHEEL_SCALE_R':'0.99'},
                        'slow_motor':{'HOST_MOTOR_TAU':'0.125'},
                        'fast_motor':{'HOST_MOTOR_TAU':'0.095'},
                    }.items():
                        tasks.append((c,p,r,'holdout_'+label,{**sens.env(p,3.5,.2),**offset}))
        results=[]
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            futures={pool.submit(harness.run,exes[c,p],'width20',r,label,e):(c,p,r,label) for c,p,r,label,e in tasks}
            for i,f in enumerate(as_completed(futures),1):
                c,p,r,label=futures[f];results.append(dict(config=c,profile=p,route=r,start=label,**f.result()))
                if i%20==0:print('PROGRESS',i,len(tasks),flush=True)
        results.sort(key=lambda z:(z['config'],z['profile'],z['route'],z['start']))
        out.write_text(json.dumps(dict(configs={c:CONFIGS[c] for c in a.configs},results=results),indent=2))
        for c in a.configs:
            v=[z for z in results if z['config']==c];o=[z for z in v if z['ok']]
            print(c,len(o),'/',len(v),'median',round(statistics.median(z['time'] for z in o),2) if o else '-', 'observer',o[0].get('observer') if o else None,flush=True)
if __name__=='__main__':main()
