"""Simulation-only R branch alternatives, retaining measured curvature guard.
The old target edge and the new target edge are distinguishable; ambiguous
black/black or partial contrast is not a reason to start a rightward crossing.
No simulator/pose inputs in these controller candidates.
"""
from stability_candidate import replace
from field_candidate import patch_front as v5_front

VARIANTS={
    'branch-edge': (75,3,0,155,False),
    'branch-edge-soft': (70,3,0,155,False),
    'branch-edge-bias': (75,3,22,145,False),
    'branch-edge-strong': (80,4,34,120,False),
    'branch-edge-lr': (75,3,22,145,True),
    'branch-exit120': (75,3,0,155,False),
    'branch-exit150': (75,3,0,155,False),
    'branch-exit120-lr': (75,3,0,155,True),
    'branch-exit120-lr-safe': (75,3,0,155,True),
    'branch-exit120-lr-final': (75,3,0,155,True),
    'branch-exit120-lr-adapt': (75,3,0,155,True),
    'branch-exit120-both': (75,3,0,155,True),
    'branch-exit120-both-bias': (75,3,22,145,True),
    'branch-exit120-both-entry20': (75,3,0,155,True),
    'branch-exit120-both-entry35': (75,3,0,155,True),
    'branch-exit120-both-entry50': (75,3,0,155,True),
    'branch-exit120-preaim12': (75,3,0,155,True),
    'branch-exit120-preaim20': (75,3,0,155,True),
    'branch-exit120-preaim28': (75,3,0,155,True),
}

def patch_front(source,variant):
    hi,stable,bias,cap,both=VARIANTS[variant]
    source=v5_front(source,'field-guard-check')
    enabled='true' if both else 'right_boundary'
    if 'both' in variant:source=mirror_curvature_guard(source)
    if '-entry' in variant:source=patch_entry_curve(source,int(variant.split('-entry')[1]))
    anchor='        float field_entry_yaw=0,field_entry_enc=0;'
    source=replace(source,anchor,anchor+'''
        unsigned branch_edge_ticks=0;
        int branch_edge_side=0;
        float branch_clear_mm=0;
        uint32_t branch_clear_us=0;
        bool branch_clear_started=false,branch_edge_wait=false;
''')
    anchor='                field_entry_yaw=field_entry_enc=0;field_entry_us=0;'
    source=replace(source,anchor,anchor+'''
                branch_edge_ticks=0;branch_edge_side=0;
                branch_clear_mm=0;branch_clear_us=0;
                branch_clear_started=false;branch_edge_wait=false;
''')
    # No stale evidence through a line-loss, blue sample, or recovery tick.
    source=replace(source,"            /* Color transitions must remain observable during event 3 crossing.",'''
            if(ENABLED && route_seq.state==ROUTE_SEQ_WAIT_T2 &&
               (recovery || !visible || blue_left || blue_right || route_settling ||
                route_cross.status==EDGE_CROSSING)){
                branch_edge_ticks=0;branch_edge_side=0;branch_edge_wait=true;
            }
'''.replace('ENABLED',enabled)+"            /* Color transitions must remain observable during event 3 crossing.")
    anchor='                route_edge_sequence_output_t event={0};'
    source=replace(source,anchor,'''
                /* A color transition is different from a valid physical edge.
                   Require a sustained, clear edge on either side before
                   commanding an edge swap at this first blue junction. */
                if(ENABLED && route_seq.state==ROUTE_SEQ_WAIT_T2 &&
                    route_seq.t2_blue_seen && route_seq.t2_black_seen){
                    if(!branch_clear_started){
                        branch_clear_started=true;branch_clear_mm=odometry.distance_mm;
                        branch_clear_us=now_hrt;
                    }
                    int side=0;
                    if(!blue_left && !blue_right){
                        if(course_left<=45 && course_right>=HIGH)side=1;
                        if(course_right<=45 && course_left>=HIGH)side=-1;
                    }
                    if(side!=0 && side==branch_edge_side){
                        if(branch_edge_ticks<STABLE)branch_edge_ticks++;
                    }else branch_edge_ticks=side?1U:0U;
                    branch_edge_side=side;
                    branch_edge_wait=branch_edge_ticks<STABLE;
                    route_seq.t2_heading_ready=route_seq.t2_heading_ready && !branch_edge_wait;
                }
'''.replace('ENABLED',enabled).replace('HIGH',str(hi)).replace('STABLE',str(stable))+anchor)
    anchor='            route_t2_branch_bias *= course_sign;'
    source=replace(source,anchor,'''
            if(ENABLED && route_seq.state==ROUTE_SEQ_WAIT_T2 && branch_clear_started){
                float rel=odometry.distance_mm-branch_clear_mm;
                if(rel>130.0f || (uint32_t)(now_hrt-branch_clear_us)>3200000U){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"BRANCH_V6 ambiguous black/blue entry; stop");break;
                }
                /* Only while a line is still optically detectable, no blind
                   feedforward: bias gently toward the intended inward branch
                   while the target edge is emerging. Old-edge tracking and
                   original PID remain active. */
                if(branch_edge_wait && !recovery && visible && !blue_left && !blue_right &&
                   course_left<=45 && course_right<HIGH &&
                   rel>=0 && rel<80.0f)
                   route_t2_branch_bias=fminf(route_t2_branch_bias,-BIAS.0f);
            }
'''.replace('ENABLED',enabled).replace('HIGH',str(hi)).replace('BIAS',str(bias))+anchor)
    anchor='        const pbio_error_t left_result = recovery_braking'
    source=replace(source,anchor,'''
        /* Only reduce speeds during the observed junction and unverified
           post-switch entry. Preserve differential ratio and recovery. */
        if(ENABLED && route_enabled && !recovery && left_speed>0 && right_speed>0 &&
           ((route_seq.state==ROUTE_SEQ_WAIT_T2 && route_seq.t2_blue_seen) ||
             (route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE && ff_anchor_event==2U &&
              CONFIRM && field_entry_level==0U))){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,CAP.0f/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
'''.replace('ENABLED',enabled).replace('CONFIRM','true' if 'both' in variant else 'right_boundary').replace('CAP',str(cap))+anchor)
    if variant.endswith(('-safe','-final','-adapt')):source=patch_l_safe(source)
    if variant.endswith(('-final','-adapt')):
        source=replace(source,'if(!armed && red && ff_anchor_event>=1U)',
                       'if(!armed && red && ff_anchor_event>=1U && ff_anchor_event<=6U)')
    if variant.endswith('-adapt'):source=patch_adaptive_edge(source)
    if '-preaim' in variant:source=patch_preaim(source,int(variant.split('-preaim')[1]))
    if variant.startswith('branch-exit'):
        source=patch_lap_exit(source,120 if '120' in variant else 150)
    return source

def patch_lap_exit(source,cap):
    # Preserve the blue/black qualification and original min-lap conditions.
    # Slow near the physically observed turn count, with a wide hysteresis
    # window; no absolute course position or predicted next blue.
    anchor="        const pbio_error_t left_result = recovery_braking"
    source=replace(source,anchor,''' 
        if(route_enabled && route_lap_tracking && !recovery &&
           (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
            route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE) &&
            fabsf(route_lap_yaw_deg)>=238.0f && left_speed>0 && right_speed>0){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,EXIT_CAP.0f/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
'''.replace('EXIT_CAP',str(cap))+anchor)
    anchor="            if (route_lap_tracking && route_lap_clear && recovery && recovery_on_curve &&"
    source=replace(source,anchor,'''
            /* An unresolved exit must not become a second lap. Local turn
               evidence is relative to event 4; bound both angle AND distance
               to tolerate an isolated encoder/gyro error without indefinite
               circling. A missing color cue fails safely. */
            if(route_lap_tracking && route_lap_clear &&
               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
                route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE) &&
               fabsf(route_lap_yaw_deg)>415.0f &&
               odometry.distance_mm-route_lap_start_mm>1800.0f){
                pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                syslog(LOG_WARNING,"BRANCH_V6 loop exit unconfirmed; stop");break;
            }
'''+anchor)
    return source

def mirror_curvature_guard(source):
    """Use canonical body direction for both courses, not an R-only sign.
    Test before adoption: L's actual mirrored optical response need not be
    identical to R and the mounting offset is unmeasured.
    """
    source=replace(source,"if(right_boundary && !armed && red && ff_anchor_event>=1U)",
                          "if(!armed && red && ff_anchor_event>=1U)")
    source=replace(source,"if(right_boundary && ff_anchor_event==2U &&",
                          "if(ff_anchor_event==2U &&")
    source=replace(source,"float de=remainderf(odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);",
                          "float de=remainderf(course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);")
    source=replace(source,"normalized_left<=45 && normalized_right>=70;\n                if(field_entry_level",
                          "course_left<=45 && course_right>=70;\n                if(field_entry_level")
    source=replace(source,"if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&",
                          "if(route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&")
    source=replace(source,"if(right_boundary && event.event_number==2U){",
                          "if(event.event_number==2U){")
    source=replace(source,"field_entry_enc=odometry.heading_rad*ODOM_RAD_TO_DEG;",
                          "field_entry_enc=course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG;")
    return source

def patch_entry_curve(source,max_bias):
    # L short sensor-forward / high slip can already have the correct target
    # edge on the straight continuation. Apply a small, bounded inward
    # curvature prior ONLY while the actual line remains visible, and stop
    # assistance as soon as both local heading measures confirm the curve.
    anchor="            route_t2_branch_bias *= course_sign;"
    return replace(source,anchor,'''
            if(!right_boundary && ff_anchor_event==2U &&
               route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&
               field_entry_level==0U && route_cross.status==EDGE_ACQUIRED &&
               !recovery && visible && !blue_left && !blue_right){
                float rel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                if(rel>=8 && rel<165 && fabsf(dy-de)<12 && course_left<60 &&
                   course_right>45 && route_yaw_rate<19){
                    float target=4.0f+.11f*rel;
                    float deficit=target-fminf(dy,de);
                    route_t2_branch_bias-=clamp_float(2.5f*deficit,0,MAX_BIAS.0f);
                }
            }
'''.replace('MAX_BIAS',str(max_bias))+anchor)

def patch_preaim(source,target):
    # First blue is a local anchor; do not use accumulated yaw from launch
    # or the uncertain end of the second 90 degree corner.
    anchor="                    branch_edge_wait=branch_edge_ticks<"
    a=source.index(anchor);b=source.index("\n",a)
    source=source[:b]+'''
                    if(!right_boundary && side==1 && late_branch.reference.reference_valid &&
                       remainderf(route_yaw-late_branch.reference.reference_deg,360.0f)<TARGET.0f)
                        branch_edge_wait=true;
'''.replace('TARGET',str(target))+source[b:]
    anchor="            route_t2_branch_bias *= course_sign;"
    source=replace(source,anchor,'''
            if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_T2 &&
               branch_clear_started && branch_edge_wait && !recovery && visible &&
               !blue_left && !blue_right && course_left<55 &&
               late_branch.reference.reference_valid &&
               odometry.distance_mm-branch_clear_mm<105.0f){
                float dy=remainderf(route_yaw-late_branch.reference.reference_deg,360.0f);
                route_t2_branch_bias=fminf(route_t2_branch_bias,-clamp_float(3.5f*(TARGET.0f-dy),0,48));
            }
'''.replace('TARGET',str(target))+anchor)
    return source

def patch_l_safe(source):
    # For L (known good actual run), keep existing switching/steering and
    # don't enforce R's strict two-tier timing. Stop only on convincing
    # local evidence of straight/wrong branch, or unarmed red.
    source=replace(source,"if(right_boundary && !armed && red && ff_anchor_event>=1U)",
                          "if(!armed && red && ff_anchor_event>=1U)")
    anchor="                    if(right_boundary && event.event_number==2U){"
    source=replace(source,anchor,"                    if(event.event_number==2U){")
    source=replace(source,"field_entry_enc=odometry.heading_rad*ODOM_RAD_TO_DEG;",
                          "field_entry_enc=course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG;")
    anchor="            if(right_boundary && ff_anchor_event==2U &&"
    # R uses course_sign=1 unchanged. L monitor uses measured, signed local
    # curvature relative to event 2; does not cap speed or withhold next blue.
    source=replace(source,anchor,'''
            if(!right_boundary && ff_anchor_event==2U &&
               route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE){
                float rel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                if((rel>440 && dy<8 && de<8) ||
                   (rel>760 && dy<19 && de<19)){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"BRANCH_V6 L insufficient curvature; stop");break;
                }
            }
'''+anchor)
    return source

def patch_adaptive_edge(source):
    # Allow a slightly weaker *target* edge only with independent local
    # evidence of a sustained inward turn from the observed blue mark.
    # Do not relax the actual edge-crossing acquisition threshold.
    anchor="                        if(course_right<=45 && course_left>=75)side=-1;"
    source=replace(source,anchor,anchor+'''
                        if(right_boundary && course_left<=25 && course_right>=68 &&
                           course_right-course_left>=55 &&
                           late_branch.reference.reference_valid &&
                           remainderf(route_yaw-late_branch.reference.reference_deg,360.0f)>=12.0f &&
                           route_yaw_rate>=-2.0f)side=1;
''')
    anchor="                if(rel>130.0f || (uint32_t)(now_hrt-branch_clear_us)>3200000U){"
    source=replace(source,anchor,'''
                bool arc_evidence=right_boundary && visible && !recovery &&
                    course_left<45 && course_right>=55 &&
                    late_branch.reference.reference_valid &&
                    remainderf(route_yaw-late_branch.reference.reference_deg,360.0f)>=12.0f;
                if(rel>(arc_evidence?165.0f:130.0f) ||
                   (uint32_t)(now_hrt-branch_clear_us)>(arc_evidence?4200000U:3200000U)){
''')
    return source
