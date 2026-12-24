"""Host-only wheel-primary, landmark and speed candidates; never patch firmware."""
from yaw_v8 import patch_front as yaw_front
from lap_v7 import patch_front as lap_front
VARIANTS=("wheel30","wheel50","landmark30","landmark50","landmark30-cruise","landmark50-cruise","landmark30-cruise-slow","cruise-gyro","landmark-adapt-cruise","landmark-adapt-cruise-slow","landmark-adapt-cruise-handoff")
def patch_front(s,name):
    assert name in VARIANTS
    anchor=name.startswith("landmark")
    cruise="cruise" in name
    s=yaw_front(s,"yaw-cal-center") if anchor else lap_front(s,"lap-final-center")
    def edit(a,b):
        nonlocal s
        assert s.count(a)==1,(name,a,s.count(a))
        s=s.replace(a,b)
    weight="fa_weight" if "adapt" in name else ".30f" if "30" in name else ".50f" if "50" in name else "ROUTE_IMU_WEIGHT"
    edit("gyro_stamp,gyro_valid,ROUTE_IMU_WEIGHT);","gyro_stamp,gyro_valid,"+weight+");")
    if anchor:
        edit('#include "yaw_observer_v8.h"','#include "yaw_observer_v8.h"\n#include "feature_anchor_v8.h"')
        edit('yaw_observer_v8_t yaw_observer;','yaw_observer_v8_t yaw_observer;\n        feature_anchor_v8_t feature_anchor;')
        edit('y8_reset(&yaw_observer);','y8_reset(&yaw_observer);fa8_reset(&feature_anchor);')
        a=s.index('            /* Only learn on a broad')
        b=s.index('            const float y8_e_rate',a)
        s=s[:a]+'''            /* Correct only from observed, known straight geometries. */
            y8_update(&yaw_observer,route_yaw,gyro_yaw,odometry.distance_mm,dt,gyro_valid,false,false);
            unsigned fa_zone=0;
            if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U &&
               odometry.distance_mm>=350 && odometry.distance_mm<=1300)fa_zone=1;
            else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U &&
               first_corner_mm>0 && odometry.distance_mm-first_corner_mm>=240 &&
               odometry.distance_mm-first_corner_mm<=710)fa_zone=2;
            else if(route_seq.state==ROUTE_SEQ_DONE && feature_anchor.final_seen &&
               odometry.distance_mm-feature_anchor.last_blue_mm>=135 &&
               odometry.distance_mm-feature_anchor.last_blue_mm<=700)fa_zone=3;
            bool fa_good=gyro_valid && visible && !recovery && recovery_resume_hrt==0 &&
               !route_settling && !route_partial && !route_corner.turning &&
               route_cross.status!=EDGE_CROSSING && !blue_left && !blue_right &&
               color_left.color!=COLOR_CLASS_RED && color_right.color!=COLOR_CLASS_RED &&
               fminf(normalized_left,normalized_right)<73 && fmaxf(normalized_left,normalized_right)>40 &&
               normalized_left+normalized_right<170 && fabsf(route_yaw_rate)<20 && fabsf(gyro_rate)<24;
            if(fa8_straight(&feature_anchor,&yaw_observer,fa_zone,fa_good,route_yaw,gyro_yaw,
                odometry.distance_mm,dt,right_boundary?1.f:-1.f)){
                syslog(LOG_NOTICE,"FEATURE_V8 straight=%u e_err=%ld g_err=%ld e_corr=%ld g_corr=%ld",
                    feature_anchor.completed,(long)(10*feature_anchor.e_error),(long)(10*feature_anchor.g_error),
                    (long)(1e6*yaw_observer.e_per_mm_target),(long)(1000*yaw_observer.g_target));
            }
''' + s[b:]
        # Record physical landmarks only after the existing sequence has accepted
        # the corresponding color + visible black/crossing evidence.
        edit('            /* Canonical R-course coordinates for route-specific gates only. */','''            unsigned fa_mark=0;
            if(ff_anchor_event==2U && route_seq.t2_black_seen && route_cross.status==EDGE_ACQUIRED &&
               !route_settling && visible && !recovery &&
               (right_boundary ? field_entry_level>=2U :
                 (odometry.distance_mm-ff_anchor_mm>=220 &&
                  remainderf(-route_yaw-field_entry_yaw,360)>=20 &&
                  remainderf(-odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360)>=14))) fa_mark=1;
            if(ff_anchor_event==4U && !route_partial && visible && !blue_left && !blue_right && !recovery)fa_mark=2;
            if(ff_anchor_event==5U && route_cross.status==EDGE_ACQUIRED && !route_settling)fa_mark=3;
            if(fa_mark && fa8_blue(&feature_anchor,fa_mark,odometry.distance_mm))
                syslog(LOG_NOTICE,"FEATURE_V8 blue=%u mm=%ld",fa_mark,(long)feature_anchor.last_blue_mm);
            if(fa8_final_blue(&feature_anchor,route_seq.state==ROUTE_SEQ_DONE &&
                route_cross.status==EDGE_ACQUIRED && !route_settling && !recovery,
                blue_left||blue_right,visible && (color_left.color==COLOR_CLASS_BLACK||color_right.color==COLOR_CLASS_BLACK),
                odometry.distance_mm,dt))
                syslog(LOG_NOTICE,"FEATURE_V8 final blue mm=%ld",(long)feature_anchor.last_blue_mm);
            /* Canonical R-course coordinates for route-specific gates only. */''')
        if "adapt" in name:
            edit('feature_anchor_v8_t feature_anchor;','feature_anchor_v8_t feature_anchor;float fa_weight=.5f;')
            edit('fa8_reset(&feature_anchor);','fa8_reset(&feature_anchor);fa_weight=.5f;')
            edit('            const float y8_e_rate=',"""            /* Wheel-primary only in identifiable straight sections. Keep
               prior fusion in corners/branch/lap, where slip is plausible. */
            float fa_desired=(fa_zone && fa_good)?.30f:.50f;
            fa_weight+=dt/(.40f+dt)*(fa_desired-fa_weight);
            const float y8_e_rate=""")
        # No hard absolute global distance correction: measured dimensions unchanged,
        # local origins used for speed windows only. Do not affect branch transitions.
    if cruise:
        edit('unsigned arc_speed_ready=0;', 'float cruise_cmd=0,cruise_good=0,cruise_bad=0;int cruise_zone=0;bool cruise_active=false; unsigned arc_speed_ready=0;')
        edit('arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;', 'cruise_cmd=cruise_good=cruise_bad=0;cruise_zone=0;cruise_active=false;arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;')
        # Remove flickering extra boost in width mode; one sustained cruise target.
        a=s.index('        if(width_seen && width_window>.75f && !boundary_lost')
        b=s.index('        if(route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen && width_rel>760',a)
        s=s[:a]+s[b:]
        cap="210.0f" if "slow" in name else "245.0f"
        a='        const pbio_error_t left_result = recovery_braking'
        edit(a,'''        /* Hold common-mode cruise, preserve differential steering. Bad
           line evidence and junction/recovery caps ALWAYS take priority. */
        int cz=0;float cr=0;
        if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U){
            cz=1;cr=odometry.distance_mm;
            if(cr<260 || cr>1450)cz=0;
        }else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U && first_corner_mm>0){
            cz=2;cr=odometry.distance_mm-first_corner_mm;
            if(cr<240 || cr>730)cz=0;
        }else if(route_seq.state==ROUTE_SEQ_DONE && FINAL_SEEN){
            cz=3;cr=odometry.distance_mm-FINAL_MM;
            if(cr<150 || cr>600)cz=0;
        }
        bool hard=route_enabled && cz && !recovery && recovery_resume_hrt==0 &&
            !route_settling && !route_partial && !route_corner.turning &&
            route_cross.status!=EDGE_CROSSING && !blue_left && !blue_right &&
            !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
            left_speed>0 && right_speed>0 &&
            center_min<79 && normalized_left+normalized_right<171 &&
            fabsf(route_heading.rate_dps)<21 && fabsf(steering)<65;
        bool stable=hard && center_min<71 && fabsf(route_heading.rate_dps)<11 &&
            fabsf(steering)<40 && (width_seen||matched);
        if(cz!=cruise_zone || !hard){
            cruise_good=cruise_bad=0;cruise_active=false;cruise_zone=cz;
        }
        if(stable){cruise_good+=dt;cruise_bad=0;}
        else if(hard){cruise_bad+=dt;if(cruise_bad>.20f){cruise_good=0;cruise_active=false;}}
        if(cruise_good>=.40f && hard)cruise_active=true;
        if(left_speed>0 && right_speed>0 && !recovery){
            float mean=.5f*(left_speed+right_speed),hi=fmaxf(left_speed,right_speed);
            float target=mean;
            if(cruise_active && hard){
                float edge_cap=cz==1?1450.f:cz==2?730.f:600.f;
                float ramp=clamp_float((edge_cap-cr)/170,0,1);
                /* Maintain a consistent command mean across small steering corrections. */
                target=fminf(165.f+(CAP-165.f)*ramp, fminf(CAP,285.f*mean/fmaxf(1,hi)));
            }
            if(cruise_active && hard){
                if(cruise_cmd<=0)cruise_cmd=mean;
                cruise_cmd+=clamp_float(target-cruise_cmd,-200.f*dt,135.f*dt);
                float ratio=cruise_cmd/fmaxf(1,mean);
                ratio=fminf(ratio,285.f/fmaxf(1,hi));
                left_speed=(int32_t)(left_speed*ratio+.5f);
                right_speed=(int32_t)(right_speed*ratio+.5f);
            }else{
                /* No delayed slowing outside a verified corridor. Upward
                   changes elsewhere are bounded without overriding lower caps. */
                if(cruise_cmd>0 && mean>cruise_cmd+135.f*dt && hard){
                    float ratio=(cruise_cmd+135.f*dt)/fmaxf(1,mean);
                    left_speed=(int32_t)(left_speed*ratio+.5f);
                    right_speed=(int32_t)(right_speed*ratio+.5f);
                }
                cruise_cmd=.5f*(left_speed+right_speed);
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;}
'''.replace("CAP",cap).replace("FINAL_SEEN","feature_anchor.final_seen" if anchor else "lr_final_blue_seen").replace("FINAL_MM","feature_anchor.last_blue_mm" if anchor else "lr_last_blue_mm")+a)
    return s
