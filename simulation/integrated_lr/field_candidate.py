"""Temporary front source patch; v3 route/stop/crossing code remains in place.
New acceleration only in conservative, landmark-relative straight windows.
No absolute pose, simulator state, recorded trajectory or future readings.
"""
from stability_candidate import replace,patch_front as v3_patch
VARIANTS={"field-260":260,"field-300":300,"field-340":340,"field-380":380,"field-guard":0,"field-guard-300":300,"field-guard-l300":300,"field-guard-check":0,"field-guard-150":0,"field-guard-230":0,"field-guard150-l300":300}

def patch_front(source,variant):
    source=v3_patch(source,"front-u")
    guard=variant.startswith("field-guard")
    cap=VARIANTS[variant]
    if guard:
        branch_cap={"field-guard-check":0,"field-guard-150":150,"field-guard-230":230,"field-guard150-l300":150}.get(variant,190)
        source=patch_branch_guard(source,branch_cap)
    if not cap:return source
    source=replace(source,"        float lr_straight_boost = 0.0f;", """        float lr_straight_boost = 0.0f;
        float field_rate=0,field_encoder_rate=0,field_error=0,field_steer=0,field_boost=0,field_evidence=0,field_yaw_delta=0;
        uint32_t field_zone=0;
        """)
    source=replace(source,"                lr_straight_boost = 0.0f;", """                lr_straight_boost = 0.0f;
                field_rate=field_encoder_rate=field_error=field_steer=field_boost=field_evidence=field_yaw_delta=0;
                field_zone=0;""")
    anchor="        bool recovery_braking = false;"
    code=r'''
        /* Field-derived candidate: instantaneous optical safety remains an
         * independent hard cutoff. Use local rate evidence rather than the
         * accumulated global yaw disagreement for a new, bounded speed bonus.
         * Existing boosts, crossing speed, and red stop thresholds unchanged. */
        const float fa=dt/(0.28f+dt);
        field_rate+=fa*(route_heading.rate_dps-field_rate);
        field_encoder_rate+=fa*(odometry.encoder_yaw_rate_deg_s-field_encoder_rate);
        field_error+=fa*(fabsf(error)-field_error);
        field_steer+=fa*(fabsf(steering)-field_steer);
        uint32_t fzone=0;float fwindow=0;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && !route_corner.turning){
            if(route_corner.initial_count==0U && odometry.distance_mm>=200.0f && odometry.distance_mm<1750.0f){
                fzone=1;fwindow=clamp_float((1750.0f-odometry.distance_mm)/400.0f,0,1);
            }else if(route_corner.initial_count==1U && first_corner_mm>0.0f){
                float rel=odometry.distance_mm-first_corner_mm;
                if(rel>=150.0f && rel<1050.0f){fzone=2;fwindow=clamp_float((1050.0f-rel)/350.0f,0,1);}
            }
        }
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && route_cross.status==EDGE_ACQUIRED &&
            lr_final_blue_seen && final_corner_mm>0.0f){
            float rel=odometry.distance_mm-lr_last_blue_mm;
            if(rel>=100.0f && rel<720.0f){fzone=3;fwindow=clamp_float((720.0f-rel)/300.0f,0,1);}
        }
        if(fzone!=field_zone){field_zone=fzone;field_yaw_delta=field_evidence=field_boost=0;}
        if(fzone)field_yaw_delta+=dt*(field_rate-field_encoder_rate);
        float fc=active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right;
        bool field_safe=fzone && fwindow>0 && matched && !recovery && recovery_resume_hrt==0U &&
            !blue_left && !blue_right && !blue_assist_active && !blue_junction_override &&
            !opposite && !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
            !route_settling && !route_partial && route_cross.status!=EDGE_CROSSING &&
            fc>=65.0f && base_speed>=135 && left_speed>0 && right_speed>0 &&
            fabsf(error)<28.0f && fabsf(steering)<55.0f && fabsf(derivative_filtered)<320.0f &&
            fabsf(route_heading.rate_dps)<26.0f && fabsf(odometry.encoder_yaw_rate_deg_s)<26.0f &&
            fabsf(field_rate)<7.5f && fabsf(field_encoder_rate)<7.5f &&
            fabsf(field_rate-field_encoder_rate)<2.5f && fabsf(field_yaw_delta)<7.5f;
        bool field_confident=field_safe && field_error<10.0f && field_steer<22.0f &&
            fabsf(field_rate)<5.0f && fabsf(field_encoder_rate)<5.0f && fabsf(field_rate-field_encoder_rate)<1.8f;
        if(!field_safe){field_evidence=field_boost=0;}
        else{
            field_evidence=clamp_float(field_evidence+dt*(field_confident?1.0f:-3.0f),0,.45f);
            float hi=fmaxf(left_speed,right_speed);
            float want=field_evidence>=.26f?fmaxf(0,CAP_DPS-hi)*fwindow:0;
            field_boost=fminf(want,field_boost+170.0f*dt);
            float ratio=1.0f+field_boost/fmaxf(1.0f,hi);
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
'''
    if variant in ("field-guard-l300","field-guard150-l300"):
        code=code.replace("bool field_safe=fzone", "bool field_safe=!right_boundary && fzone")
    return replace(source,anchor,code.replace("CAP_DPS",f"{cap}.0f")+anchor)

def instrument(source):
    # Host-only current-run calibration injection, and telemetry using the
    # exact values exposed to the controller (not the logged run's timeline).
    source=replace(source,"void Main(intptr_t exinf)\n{", """void Main(intptr_t exinf)
{
    extern void host_field_calibration(float*,float*,float*,float*);
    host_field_calibration(&saved_calibration.white_left,&saved_calibration.black_left,
        &saved_calibration.white_right,&saved_calibration.black_right);""")
    anchor="            append_run_log("
    return replace(source,anchor,'''            printf("FIELDTRACE,%u,%.3f,%.3f,%.3f,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%d,%d,%u\\n",
                (unsigned)((now_hrt-run_start_hrt)/1000U),odometry.distance_mm,
                odometry.linear_speed_mm_s,odometry.heading_rad*ODOM_RAD_TO_DEG,
                (long)left_speed,(long)right_speed,normalized_left,normalized_right,
                imu_gyro_latest[2]-imu_z_bias_dps,odometry.encoder_yaw_rate_deg_s,
                recovery,line_state,(unsigned)route_seq.state);
'''+anchor)

def patch_branch_guard(source,branch_cap=190):
    """R-only branch verification from real observations, no map/pose.
    Edge acquisition alone does not establish the identity of the black line.
    Confirm continued signed curvature after event 2, in bounded stages.
    Stop rather than guess at an unobserved route or launch a blind reverse.
    """
    anchor="        float lr_straight_boost = 0.0f;"
    source=replace(source,anchor,anchor+"""
        unsigned field_entry_level=0,field_early_red_ticks=0;
        float field_entry_yaw=0,field_entry_enc=0;
        uint32_t field_entry_us=0;""")
    anchor="                lr_straight_boost = 0.0f;"
    source=replace(source,anchor,anchor+"""
                field_entry_level=field_early_red_ticks=0;
                field_entry_yaw=field_entry_enc=0;field_entry_us=0;""")
    anchor="            const field_goal_status_t goal = field_goal_update(&field_goal, armed, red,"
    source=replace(source,anchor,"""
            if(right_boundary && !armed && red && ff_anchor_event>=1U) {
                if(++field_early_red_ticks>=3U){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"FIELD_BRANCH unarmed red: route incomplete");break;
                }
            }else field_early_red_ticks=0;
"""+anchor)
    anchor="            if (route_lap_tracking) {"
    source=replace(source,anchor,"""
            if(right_boundary && ff_anchor_event==2U &&
              route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE){
                float travel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                bool edge_ok=route_cross.status==EDGE_ACQUIRED && !route_settling &&
                    !recovery && visible && !blue_left && !blue_right &&
                    normalized_left<=45 && normalized_right>=70;
                if(field_entry_level==0 && travel>=90 && dy>=12 && de>=8 && edge_ok){
                    field_entry_level=1;
                    syslog(LOG_NOTICE,"FIELD_BRANCH curvature confirmed tier=1");
                }
                if(field_entry_level==1 && travel>=250 && dy>=27 && de>=20 && edge_ok){
                    field_entry_level=2;
                    syslog(LOG_NOTICE,"FIELD_BRANCH curvature confirmed tier=2");
                }
                if((field_entry_level==0 && travel>380) ||
                   (field_entry_level<2 && (travel>730 || (uint32_t)(now_hrt-field_entry_us)>11000000U))){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"FIELD_BRANCH insufficient curvature tier=%u mm=%ld yaw=%ld enc=%ld",
                      field_entry_level,(long)travel,(long)dy,(long)de);break;
                }
            }
"""+anchor)
    # When still verifying, withhold the *next* event, not the physical
    # edge transition itself. That avoids a second switch on the same stripe.
    anchor="                route_edge_sequence_output_t event = route_edge_sequence_update("
    source=replace(source,anchor,"""
                if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&
                   ff_anchor_event==2U && field_entry_level<2U){
                    route_seq.blue_ticks=0;
                }else
"""+anchor.replace("route_edge_sequence_output_t event = ",""))
    # A declaration is required outside the conditional; initialize no-event.
    anchor="                if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&"
    source=replace(source,anchor,"""                route_edge_sequence_output_t event={0};
"""+anchor)
    source=replace(source,"                    route_edge_sequence_update(&route_seq,", "                    event = route_edge_sequence_update(&route_seq,") if "                    route_edge_sequence_update(&route_seq," in source else replace(source,"                route_edge_sequence_update(&route_seq,", "                event = route_edge_sequence_update(&route_seq,")
    anchor="                    ff_anchor_event=event.event_number;ff_trim=1.0f;ff_fit_ticks=0;"
    source=replace(source,anchor,anchor+"""
                    if(right_boundary && event.event_number==2U){
                        field_entry_level=0;field_entry_yaw=route_yaw;
                        field_entry_enc=odometry.heading_rad*ODOM_RAD_TO_DEG;
                        field_entry_us=now_hrt;
                    }""")
    anchor="        const pbio_error_t left_result = recovery_braking"
    if branch_cap: source=replace(source,anchor,"""
        /* The branch, unlike the long straight, is a low-speed measured
         * operation. Do not override recovery or flatten differential steer. */
        if(right_boundary && route_enabled && !recovery && left_speed>0 && right_speed>0 &&
            (route_seq.state==ROUTE_SEQ_WAIT_T2 ||
              (route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE && field_entry_level==0U))){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,BRANCH_CAP/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
""".replace("BRANCH_CAP",f"{branch_cap}.0f")+anchor)
    return source
