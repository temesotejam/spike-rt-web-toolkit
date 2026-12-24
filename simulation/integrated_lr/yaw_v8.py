"""Actual-data-informed relative drift candidate, host-only."""
from lap_v7 import patch_front as lap_front
VARIANTS=("yaw-cal","yaw-cal-center","yaw-cal-center-handoff","yaw-cal-center-local","yaw-cal-center-local-handoff")
def patch_front(s,name):
    assert name in VARIANTS
    s=lap_front(s,"lap-margin" if name=="yaw-cal" else "lap-final-center")
    def edit(a,b):
        nonlocal s
        assert s.count(a)==1,(name,a,s.count(a))
        s=s.replace(a,b)
    edit('#include "route_heading_fusion.h"','#include "route_heading_fusion.h"\n#include "yaw_observer_v8.h"')
    edit('        route_heading_t route_heading;','        route_heading_t route_heading;\n        yaw_observer_v8_t yaw_observer;')
    edit('                route_heading_reset(&route_heading);','                route_heading_reset(&route_heading);\n                y8_reset(&yaw_observer);')
    a='            /* Persistent gyro/encoder disagreement is observable,'
    edit(a,'''            /* Only learn on a broad, observed initial straight.
               Preserve raw measurements for independent branch protection and CSV. */
            bool y8_zone=route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                route_corner.initial_count==0U && !route_corner.turning &&
                odometry.distance_mm>=180 && odometry.distance_mm<=1800 &&
                !route_settling && !route_partial && route_cross.status!=EDGE_CROSSING &&
                !recovery && recovery_resume_hrt==0U && !blue_left && !blue_right &&
                color_left.color!=COLOR_CLASS_RED && color_right.color!=COLOR_CLASS_RED &&
                fabsf(route_yaw_rate)<30 && fabsf(gyro_rate)<30;
            bool y8_optical=visible && fminf(normalized_left,normalized_right)<76 &&
                fmaxf(normalized_left,normalized_right)>41 &&
                normalized_left+normalized_right<172;
            if(y8_update(&yaw_observer,route_yaw,gyro_yaw,odometry.distance_mm,dt,
                         gyro_valid,y8_zone,y8_optical)){
                syslog(LOG_NOTICE,"YAW_V8 calibration windows=%u enc=%ld gyro=%ld residual=%ld good=%ld gyro_bias=%ld wheel_skew=%ld",
                    yaw_observer.windows,(long)(1000*yaw_observer.last_e_slope),
                    (long)(1000*yaw_observer.last_g_slope),(long)(1000*yaw_observer.last_resid),
                    (long)(1000*yaw_observer.last_good_fraction),(long)(1000*yaw_observer.g_target),
                    (long)(1e6*yaw_observer.e_per_mm_target));
            }
            const float y8_e_rate=route_yaw_rate-yaw_observer.e_per_mm*odometry.linear_speed_mm_s;
            const float y8_g_rate=gyro_rate-yaw_observer.g_bias;
'''+a)
    edit('route_heading_update(&route_heading,route_yaw,route_yaw_rate,\n                gyro_yaw,gyro_rate,gyro_stamp,gyro_valid,ROUTE_IMU_WEIGHT);',
         'route_heading_update(&route_heading,route_yaw-yaw_observer.e_off,y8_e_rate,\n                gyro_yaw-yaw_observer.g_off,y8_g_rate,gyro_stamp,gyro_valid,ROUTE_IMU_WEIGHT);')
    # Old per-run uncertainty latch based on global, uncorrected heading
    # difference can inhibit all later acceleration, even after reliable line
    # re-acquisition. Local rate agreement alternative, with hysteresis.
    if "local" in name:
        a=s.index('            /* Persistent gyro/encoder disagreement is observable')
        b=s.index('            route_heading_update(&route_heading',a)
        s=s[:a]+'''            if(gyro_valid){
                float residual=y8_g_rate-y8_e_rate;
                float q=dt/(.45f+dt);
                speed_yaw_residual+=q*(residual-speed_yaw_residual);
                middle_rate_residual=speed_yaw_residual;
                if(fabsf(speed_yaw_residual)>2.0f){
                    if(speed_uncertain_ticks<100U)++speed_uncertain_ticks;
                }else if(fabsf(speed_yaw_residual)<.85f && speed_uncertain_ticks>0U)
                    --speed_uncertain_ticks;
                if(speed_uncertain_ticks>=40U){
                    segment_launch_uncertain=true;middle_odo_uncertain=true;
                }else if(speed_uncertain_ticks==0U && !recovery && visible &&
                          !route_settling && !route_partial && !blue_left && !blue_right){
                    segment_launch_uncertain=false;middle_odo_uncertain=false;
                }
            }else {segment_launch_uncertain=true;middle_odo_uncertain=true;}
''' +s[b:]
    return s
