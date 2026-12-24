"""V11: actual V10 source; no hidden route truth or prerecorded state in control."""
VARIANTS=('v11-guard','v11-rebase','v11-rebase8','v11-assist','v11-assist8','v11-balance','v11-balance-r','v11-balance-strong','v11-selective','v11-corner78','v11-corner82','v11-crosssoft','v11-guardwide','v11-entry15','v11-entry22','v11-entry15slow','v11-gate-only','v11-gate-r')
def patch(s,variant):
    assert variant in VARIANTS
    def e(a,b):
        nonlocal s
        assert s.count(a)==1,(variant,a,s.count(a))
        s=s.replace(a,b)
    # Existing L stop was too late and only evaluated before first blue, so an
    # unintended blue observation on the straight bypassed its curvature gate.
    a=s.index('            if(!right_boundary && ff_anchor_event==2U &&\n')
    b=s.index('            if (route_lap_tracking) {',a)
    old=s[a:b]
    new='''            if(ff_anchor_event==2U && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE){
                float travel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                bool edge_ok=route_cross.status==EDGE_ACQUIRED && !route_settling &&
                    !recovery && visible && !blue_left && !blue_right &&
                    course_left<=45 && course_right>=70;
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
'''
    s=s[:a]+new+s[b:]
    e('if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&\n                   ff_anchor_event==2U && field_entry_level<2U)', 'if(route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&\n                   ff_anchor_event==2U && field_entry_level<2U)')
    # Gate post-entry landmark correction and speed boosts for both courses.
    if variant not in ('v11-gate-only','v11-gate-r'):
        e('''(right_boundary ? field_entry_level>=2U :
                 (odometry.distance_mm-ff_anchor_mm>=220 &&
                  remainderf(-route_yaw-field_entry_yaw,360)>=20 &&
                  remainderf(-odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360)>=14))''','''field_entry_level>=2U''')
        e('right_boundary && field_entry_level==0U)))','field_entry_level==0U)))')
    if variant.startswith('v11-balance') or variant in ('v11-selective','v11-corner78','v11-corner82','v11-crosssoft','v11-guardwide','v11-entry15','v11-entry22','v11-entry15slow','v11-gate-only','v11-gate-r'):
        # L baseline had better geometric entry in our model, and stronger
        # localized traction perturbations bias the wheel reference during
        # event 2. Keep two-source confirmation but let the observed arc
        # develop within a larger bounded distance; do not accept blue early.
        e('field_entry_level==0 && travel>380','field_entry_level==0 && travel>(right_boundary?380.f:620.f)')
        e('travel>730 || (uint32_t)(now_hrt-field_entry_us)>11000000U','travel>(right_boundary?730.f:950.f) || (uint32_t)(now_hrt-field_entry_us)>(right_boundary?11000000U:14500000U)')
    if variant in ('v11-guard','v11-guardwide','v11-gate-only'):return s
    # Use first *qualified* blue rather than premature second-corner recognition
    # for branch-relative FF. Baseline anchor may be ~20deg before actual tangent.
    e('''                    route_t2_branch_started = true;
                    route_t2_branch_start_us = now_hrt;''','''                    route_t2_branch_started = true;
                    route_branch_assist_reference(&route_branch_assist,route_yaw);
                    route_t2_branch_start_us = now_hrt;''')
    if variant in ('v11-selective','v11-corner78','v11-corner82','v11-crosssoft'):
        e('route_branch_assist_reference(&route_branch_assist,route_yaw);\n                    route_t2_branch_start_us',
          'if(remainderf(route_yaw-route_branch_assist.reference_deg,360.f)>=14.f && fabsf(route_yaw_rate)<15.f)route_branch_assist_reference(&route_branch_assist,route_yaw);\n                    route_t2_branch_start_us')
    if variant in ('v11-corner78','v11-corner82'):
        # Candidate only: postpone L's early second-turn confirmation until
        # more of the physically observed turn has occurred.
        e('route_corner.continuous_deg-route_corner.reference_deg>=68.0f', 'route_corner.continuous_deg-route_corner.reference_deg>='+('78.0f' if variant.endswith('78') else '82.0f'))
    if variant=='v11-crosssoft':
        e('cross_bias = LR_CROSS2_BIAS;', 'cross_bias = !right_boundary?35.f:LR_CROSS2_BIAS;')
        e('cross_bias = LR_CROSS2_LATE_BIAS;', 'cross_bias = !right_boundary?40.f:LR_CROSS2_LATE_BIAS;')
    if variant in ('v11-balance-r','v11-gate-r'):
        e('route_branch_assist_reference(&route_branch_assist,route_yaw);\n                    route_t2_branch_start_us','if(right_boundary)route_branch_assist_reference(&route_branch_assist,route_yaw);\n                    route_t2_branch_start_us')
    if variant=='v11-balance-strong':
        e('#define ROUTE_T2_ADAPT_MAX_MM 100.0f','#define ROUTE_T2_ADAPT_MAX_MM 140.0f')
        e('#define ROUTE_T2_ADAPT_MAX_US 2200000U','#define ROUTE_T2_ADAPT_MAX_US 2800000U')
    if variant.endswith('8') or variant.startswith('v11-balance') or variant=='v11-gate-r':
        e('#define ROUTE_T2_ADAPT_TARGET_DEG 10.0f','#define ROUTE_T2_ADAPT_TARGET_DEG 8.0f')
    if variant.startswith('v11-entry'):
        target='22.f' if variant=='v11-entry22' else '15.f'
        # The stronger L-only branch intent is based on a newly observed
        # blue reference, with bounded travel/time and active optical PID.
        e('branch_in_window,route_yaw,ROUTE_T2_ADAPT_TARGET_DEG);','branch_in_window,route_yaw,right_boundary?ROUTE_T2_ADAPT_TARGET_DEG:'+target+');')
        e('visible,recovery,route_yaw,ROUTE_T2_ADAPT_TARGET_DEG,\n                    ROUTE_T2_ADAPT_KP,ROUTE_T2_ADAPT_MAX_DPS);',
          'visible,recovery,route_yaw,right_boundary?ROUTE_T2_ADAPT_TARGET_DEG:'+target+',\n                    ROUTE_T2_ADAPT_KP,right_boundary?ROUTE_T2_ADAPT_MAX_DPS:60.f);')
        if variant.endswith('slow'):
            e('float ratio=fminf(1.0f,155.0f/fmaxf(1.0f,hi));','float ratio=fminf(1.0f,(right_boundary?155.0f:120.0f)/fmaxf(1.0f,hi));')
    if variant.startswith('v11-assist'):
        # Keep first branch turn under optical feedback, no pivot/in-place.
        # Use earlier common-mode speed cap and a small curvature assist while
        # the observed junction is under the sensors.
        e('''            route_t2_branch_bias *= course_sign;
            if (route_cross.status == EDGE_CROSSING)''','''            if(ff_anchor_event==2U && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&
               field_entry_level==0 && route_cross.status==EDGE_ACQUIRED && !route_settling &&
               !recovery && visible && !blue_left && !blue_right &&
               course_left<=45 && course_right>=55 &&
               odometry.distance_mm-ff_anchor_mm<200.f){
                float rel=remainderf(route_yaw-field_entry_yaw,360.f);
                route_t2_branch_bias-=fminf(18.f,fmaxf(0.f,(12.f-rel)*1.5f));
            }
            route_t2_branch_bias *= course_sign;
            if (route_cross.status == EDGE_CROSSING)''')
    return s
