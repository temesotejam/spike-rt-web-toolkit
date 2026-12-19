"""Host-only front controller candidates. Exact anchors protect against stale main source."""
def patch_front(source, policy):
    if policy >= 116:
        s=patch_front(source,113 if policy==116 else 110)
        old='bool ff_fit_ok=ff_ok && abs_error'
        assert s.count(old)==1
        s=s.replace(old,'bool ff_fit_ok=ff_ok && route_heading.gyro_used && abs_error')
        if policy==116:
            old='if(center_mix>.7f && abs_error<16.0f'
            assert s.count(old)==1
            s=s.replace(old,'if(center_mix>.7f && route_heading.gyro_used && abs_error<16.0f')
        return s
    if policy >= 110:
        base=108 if policy in (110,111,112,113) else 102
        return patch_adaptive_ff(patch_front(source,base),policy)
    if policy >= 100:
        base={100:75,101:75,102:75,103:90,104:91,105:92,106:94,107:77,108:81,109:76}[policy]
        return patch_cross1_guard(patch_front(source,base),policy)
    if policy >= 90:
        return patch_center_speed(patch_front(source,77 if policy in (90,91,92,93,94,95) else 75),policy)
    if policy >= 76:
        return patch_conservative_speed(patch_front(source,75),policy)
    if policy >= 72:
        return patch_extra_arc(patch_front(source,71 if policy in (73,75) else 68),policy)
    if policy >= 64:
        return patch_straight_anchor(patch_front(source,54),policy)
    if policy >= 56:
        base=52 if policy in (56,58,60,62) else 54
        return patch_landmark_fast(patch_front(source,base),policy)
    if policy >= 48:
        return patch_landmark_ff(patch_front(source,36),policy)
    if policy >= 44:
        base_loop=35 if policy in (44,45) else 37
        first=39 if policy in (44,46) else 42
        return patch_initial_speed(patch_front(source,base_loop),first)
    if policy >= 39:
        return patch_initial_speed(patch_global_speed(patch_front(source,20),29),policy)
    if policy >= 35:
        return patch_entry_qualified_loop(patch_small_loop(patch_global_speed(patch_front(source,20),29),32),policy)
    if policy >= 30:
        return patch_small_loop(patch_global_speed(patch_front(source,20),29),policy)
    if policy >= 23:
        return patch_global_speed(patch_front(source,20),policy)
    if policy == 0:
        return source
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1:
            raise RuntimeError(f"Front candidate anchor {a[:100]!r}: count={source.count(a)}")
        source=source.replace(a,b)
    replace('if (!recovery) route_lap_yaw_deg += dy;',
            'if (!recovery || (recovery_on_curve && odometry.linear_speed_mm_s>5.0f)) route_lap_yaw_deg += dy;')
    replace('ROUTE_LAP_EXIT_MIN_DEG,ROUTE_LAP_EXIT_CLEAR_US,',
            '280.0f,ROUTE_LAP_EXIT_CLEAR_US,' if policy<=2 else 'ROUTE_LAP_EXIT_MIN_DEG,ROUTE_LAP_EXIT_CLEAR_US,')
    replace('gap_us = LR_CROSS8_GAP;', 'gap_us = 700000U; timeout_us += 750000U;')
    if policy==2:
        replace('route_edge_sequence_output_t event = route_edge_sequence_update(&route_seq, now_hrt, corner.second_90_complete, corner.final_90_complete,',
            """if (route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && !route_corner.final_done &&
                    route_corner.turning && route_corner.continuous_deg-route_corner.reference_deg>=58.0f &&
                    route_corner.continuous_deg-route_corner.reference_deg<=105.0f && route_yaw_rate>0 &&
                    !blue_left && !blue_right && correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)) {
                    route_corner.final_done=true; route_corner.turning=false; corner.final_90_complete=true;
                }
                route_edge_sequence_output_t event = route_edge_sequence_update(&route_seq, now_hrt, corner.second_90_complete, corner.final_90_complete,""")
    if policy>=3:
        # Preserve late-blue evidence during moving recovery without changing
        # commanded edge during recovery. Require a physically observed blue
        # on three updates. The normal sequence still requires black confirm.
        replace('            /* Color transitions must remain observable during event 3 crossing.',
            """            if (route_lap_tracking && route_lap_clear && recovery && recovery_on_curve &&
                 (blue_left || blue_right) && (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
                  route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE)) {
                route_lap_exit_update(&route_lap_exit, now_hrt,odometry.distance_mm,route_lap_yaw_deg,true,
                    ROUTE_LAP_EXIT_MIN_DEG, ROUTE_LAP_EXIT_CLEAR_US,ROUTE_LAP_EXIT_MAX_AGE_US,ROUTE_LAP_EXIT_MAX_MM);
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
                   route_edge_sequence_confirm(&route_seq.blue_ticks,true)){
                    route_seq.state=ROUTE_SEQ_SECOND_BLUE_ACTIVE;route_seq.black_ticks=0;
                }
            }
            /* Color transitions must remain observable during event 3 crossing.""")
        replace('course_left <= ROUTE_LAP_EXIT_LEFT_MAX;',
            """(course_left <= ROUTE_LAP_EXIT_LEFT_MAX ||
                    (fabsf(route_lap_yaw_deg)>=298.0f && course_left>=70.0f && course_right<=75.0f));""")
        # Corner detector is one-shot, but corner done persists; wait to
        # start edge crossing until either edge is actually visible.
        replace('route_edge_sequence_output_t event = route_edge_sequence_update(&route_seq, now_hrt, corner.second_90_complete, corner.final_90_complete,',
            """if(route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && route_corner.final_done){
                    corner.final_90_complete= !blue_left && !blue_right &&
                      ((normalized_left<=45 && normalized_right>=70) ||
                       (normalized_right<=45 && normalized_left>=70));
                }
                route_edge_sequence_output_t event = route_edge_sequence_update(&route_seq, now_hrt, corner.second_90_complete, corner.final_90_complete,""")
    if policy>=2:
        replace('route_seq.t5_exit_ready = exit.ready;', """route_seq.t5_exit_ready = exit.ready;
                    if(exit.ready || ((now_hrt/10000U)%10U)==0 && (blue_left || blue_right || route_lap_exit.blue_seen))
                        syslog(LOG_NOTICE,"LAP_DIAG mm=%ld yaw=%ld blue=%d ready=%d B=%ld D=%ld",
                        (long)(odometry.distance_mm-route_lap_start_mm),(long)route_lap_yaw_deg,
                        blue_left||blue_right,exit.ready,(long)course_left,(long)course_right);""")
    if policy>=4:
        # Extra local straight boost. Leave the older pessimistic global
        # uncertainty latch intact for corner/arc control, and prove straight
        # motion again from direct sensors + relative landmark distance.
        replace('    unsigned arc_speed_ready=0;float arc_speed_ratio=0;',
            '    unsigned arc_speed_ready=0;float arc_speed_ratio=0; unsigned local_fast_ticks=0; float local_fast_add=0;')
        replace('arc_speed_ready=0;arc_speed_ratio=0;late_t6_uncertain=false;',
            'arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;local_fast_add=0;late_t6_uncertain=false;')
        replace('        /* Curvature-preserving speed boost: use observable expected edge',
            """        /* Local straight-only speed increment, capped before the next
         * corner or marker. Distances are relative to sensed route events. */
        float local_window=0.0f;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && !route_corner.turning){
            if(route_corner.initial_count==0U && odometry.distance_mm>=240.0f)
                local_window=clamp_float((1750.0f-odometry.distance_mm)/350.0f,0,1);
            else if(route_corner.initial_count==1U && first_corner_mm>0 && mid_rel>=200.0f)
                local_window=clamp_float((1100.0f-mid_rel)/350.0f,0,1);
        }
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen && post_rel>=120.0f)
            local_window=fmaxf(local_window,clamp_float((790.0f-post_rel)/300.0f,0,1));
        float local_contrast=active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right;
        bool local_fast_ok=local_window>0 && matched && !recovery && recovery_resume_hrt==0U &&
          !route_settling && !route_partial && !blue_left && !blue_right && !blue_junction_override &&
          !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
          route_cross.status!=EDGE_CROSSING && local_contrast>=65.0f && base_speed>=150 &&
          abs_error<10.0f && fabsf(derivative_filtered)<140.0f && fabsf(steering)<25.0f &&
          fabsf(odometry.curvature_per_m)<.55f && fabsf(odometry.encoder_yaw_rate_deg_s)<7.0f &&
          fabsf(route_heading.rate_dps)<9.0f && left_speed>0 && right_speed>0;
        if(local_fast_ok){if(local_fast_ticks<40U)++local_fast_ticks;}else local_fast_ticks=0;
        float local_hi=(float)(left_speed>right_speed?left_speed:right_speed);
        float local_cap=segment_launch_uncertain?420.0f:560.0f;
        float local_conf=clamp_float((10.0f-abs_error)/6.0f,0,1)*
                         clamp_float((7.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/5.0f,0,1);
        float local_want=local_fast_ticks>=40U?fmaxf(0,local_cap-local_hi)*local_conf*local_window:0;
        local_fast_add=fminf(local_want,local_fast_add+220.0f*dt);
        /* Multiply both wheel commands rather than reducing curvature. */
        float local_ratio=1.0f+local_fast_add/fmaxf(1.0f,local_hi);
        left_speed=(int32_t)(left_speed*local_ratio+0.5f);
        right_speed=(int32_t)(right_speed*local_ratio+0.5f);
        /* Curvature-preserving speed boost: use observable expected edge""")
    if policy>=5:
        # Conservative speed candidate. Uncertain launch/odometry retains
        # baseline profile. Require agreement of independently observed rates,
        # use earlier braking windows and smaller headroom.
        replace('local_contrast>=65.0f && base_speed>=150', 'local_contrast>=68.0f && base_speed>=150 && !segment_launch_uncertain && !middle_odo_uncertain')
        replace('abs_error<10.0f && fabsf(derivative_filtered)<140.0f', 'abs_error<8.0f && fabsf(derivative_filtered)<115.0f')
        replace('fabsf(route_heading.rate_dps)<9.0f && left_speed>0', 'fabsf(route_heading.rate_dps)<7.0f && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.2f && left_speed>0')
        replace('float local_cap=segment_launch_uncertain?420.0f:560.0f;', 'float local_cap=520.0f;')
        replace('(1750.0f-odometry.distance_mm)/350.0f','(1680.0f-odometry.distance_mm)/350.0f')
        replace('(1100.0f-mid_rel)/350.0f,0,1);','(1050.0f-mid_rel)/350.0f,0,1);')
        replace('(790.0f-post_rel)/300.0f','(760.0f-post_rel)/300.0f')
    if policy>=6:
        # Rate feedback during the already detected middle straight. Unlike
        # map steering this only damps measured yaw and is disabled near turns.
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            """        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
              route_corner.initial_count==1U && !route_corner.turning && first_corner_mm>0 &&
              odometry.distance_mm-first_corner_mm>=100.0f &&
              odometry.distance_mm-first_corner_mm<=1150.0f &&
              matched && !recovery && !blue_left && !blue_right && !route_settling &&
              route_cross.status!=EDGE_CROSSING && !boundary_lost && !transition_uncertain &&
              fabsf(odometry.curvature_per_m)<1.5f){
            steering+=clamp_float(.7f*route_heading.rate_dps,-15.0f,15.0f);
        }
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
    if policy==7:
        # Use additional speed only in middle/final straights, preserving the
        # original first-corner entry conditions. Keep the tight measurement gate.
        replace('if(route_corner.initial_count==0U && odometry.distance_mm>=240.0f)',
                'if(false && route_corner.initial_count==0U && odometry.distance_mm>=240.0f)')
    if policy>=8:
        # Target only the requested segments. Move the reflection setpoint
        # a little onto the outer shoulder rather than a saturated plateau.
        # The shoulder provides signed optical feedback earlier than the
        # original white/black sum=100 (no geometric truth is available).
        replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
            """        float focus_mid_rel=odometry.distance_mm-first_corner_mm;
        float focus_post_rel=odometry.distance_mm-lr_last_blue_mm;
        float focus_window=0.0f;
        bool focus_mid=route_enabled && !right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
          route_corner.initial_count==1U && first_corner_mm>0 && !route_corner.turning &&
          focus_mid_rel>=100.0f && focus_mid_rel<1250.0f;
        bool focus_final=route_enabled && route_seq.state==ROUTE_SEQ_DONE && route_cross.status==EDGE_ACQUIRED &&
          final_corner_mm>0 && lr_final_blue_seen && focus_post_rel>=65.0f && focus_post_rel<880.0f;
        if(focus_mid)focus_window=fminf(clamp_float((focus_mid_rel-100.0f)/120.0f,0,1),
                                  clamp_float((1250.0f-focus_mid_rel)/240.0f,0,1));
        if(focus_final)focus_window=fminf(clamp_float((focus_post_rel-65.0f)/100.0f,0,1),
                                    clamp_float((880.0f-focus_post_rel)/260.0f,0,1));
        bool focus_visible=focus_window>0 && !recovery && recovery_resume_hrt==0U &&
          !route_settling && !route_partial && !blue_left && !blue_right && !blue_junction_override &&
          !opposite && !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
          route_cross.status!=EDGE_CROSSING &&
          (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>=40.0f &&
          fabsf(odometry.curvature_per_m)<1.5f;
        if(focus_visible){
            float shoulder=FOCUS_SHOULDER*focus_window;
            error=sign*((normalized_left+normalized_right)-100.0f-shoulder)*0.5f;
        }
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);""")
        replace('float shoulder=FOCUS_SHOULDER*focus_window;', f'float shoulder={18.0 if policy in (8,10,12) else 0.0:.1f}f*focus_window;')
        # Additional rate damping in both target windows; reduce yaw excursions
        # through an optically flat plateau. No change outside them.
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            """        if(focus_visible){
            steering+=clamp_float(FOCUS_DAMP*route_heading.rate_dps,-22.0f,22.0f);
        }
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
        replace('FOCUS_DAMP', '(focus_final && !right_boundary?1.0f:2.2f)' if policy==13 else ('1.0f' if policy in (8,9,10) else '2.2f'))
        if policy>=10:
            # Allow locally qualified extra speed even after a bad launch, but
            # never ignore current disagreement or lost evidence.
            replace('local_contrast>=68.0f && base_speed>=150 && !segment_launch_uncertain && !middle_odo_uncertain',
                'local_contrast>=68.0f && base_speed>=150 && ((!segment_launch_uncertain && !middle_odo_uncertain) || (focus_visible && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<0.8f))')
            replace('float local_cap=520.0f;', 'float local_cap=(focus_visible?570.0f:520.0f);')
        if policy>=13:
            # Measure eligibility and command profile only in target windows.
            replace('        /* Multiply both wheel commands rather than reducing curvature. */',
              """        if((focus_mid || focus_final) && ((now_hrt/10000U)%20U)==0U)
            syslog(LOG_NOTICE,"FOCUS t=%lu M=%d F=%d rel=%ld w=%ld visible=%d matched=%d err=%ld yr=%ld add=%ld hi=%ld norm=%ld,%ld",
             (unsigned long)now_hrt,focus_mid,focus_final,(long)(focus_mid?focus_mid_rel:focus_post_rel),
             (long)(focus_window*100),focus_visible,matched,(long)(error*10),(long)(route_heading.rate_dps*10),
             (long)local_fast_add,(long)local_hi,(long)normalized_left,(long)normalized_right);
        /* Multiply both wheel commands rather than reducing curvature. */""")
    if 14<=policy<=16:
        # Final straight only: learn a local orientation from sustained
        # direct optical evidence. Use short-horizon fused yaw, never map
        # pose or an absolute heading. Reset when the line is lost.
        replace('unsigned local_fast_ticks=0; float local_fast_add=0;',
                'unsigned local_fast_ticks=0; float local_fast_add=0; unsigned final_ref_ticks=0; float final_ref_yaw=0;')
        replace('local_fast_ticks=0;local_fast_add=0;late_t6_uncertain=false;',
                'local_fast_ticks=0;local_fast_add=0;final_ref_ticks=0;final_ref_yaw=0;late_t6_uncertain=false;')
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            """        if(!focus_final || recovery || boundary_lost || blue_left || blue_right ||
              fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)>2.5f)
            final_ref_ticks=0;
        if(focus_final && focus_visible && matched && fabsf(error)<12.0f &&
            fabsf(route_heading.rate_dps)<4.0f &&
            fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.2f &&
            focus_post_rel>=100.0f && final_ref_ticks<30U){
            if(final_ref_ticks==0U)final_ref_yaw=route_heading.yaw_deg;
            else final_ref_yaw+=(route_heading.yaw_deg-final_ref_yaw)/(float)(final_ref_ticks+1U);
            ++final_ref_ticks;
        }else if(final_ref_ticks<30U)final_ref_ticks=0;
        if(focus_final && focus_visible && final_ref_ticks>=30U){
            float yaw_err=route_heading.yaw_deg-final_ref_yaw;
            if(fabsf(yaw_err)>7.0f)final_ref_ticks=0;
            else {
                /* Shift the local reference slowly under optical feedback;
                 * prevents gyro bias from fighting a persistent line error. */
                final_ref_yaw-=clamp_float(REF_ADAPT*error,-2.0f,2.0f)*dt;
                steering+=focus_window*clamp_float(REF_GAIN*yaw_err,-22.0f,22.0f);
            }
        }
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
        replace('REF_ADAPT', '0.32f' if policy in (14,15) else '0.55f')
        replace('REF_GAIN', '4.5f' if policy in (14,15) else '7.0f')
        if policy==15:
            # When local heading is anchored, use earlier, stronger
            # acceleration but taper it ahead of the shortest observed
            # approach to red. No increase when the optical edge is lost.
            replace('float local_cap=(focus_visible?570.0f:520.0f);',
                    'float local_cap=(focus_final && final_ref_ticks>=30U?620.0f:(focus_visible?570.0f:520.0f));')
            replace('float post_limit=segment_launch_uncertain?405.0f:500.0f;',
                    'float post_limit=(focus_final && final_ref_ticks>=30U && focus_visible)?530.0f:(segment_launch_uncertain?405.0f:500.0f);')
    if policy>=17:
        # Final-only acceleration test: retain direct edge confirmation and
        # existing taper-to-red, but avoid waiting twice to ramp once stable.
        # L/R middle behaviour remains identical to policy 11.
        replace('local_fast_add+220.0f*dt','local_fast_add+(focus_final && focus_visible?FOCUS_RAMP:220.0f)*dt')
        replace('FOCUS_RAMP','460.0f' if policy>=19 or policy==17 else '330.0f')
        replace('float local_cap=(focus_visible?570.0f:520.0f);',
                'float local_cap=(focus_final && focus_visible?FOCUS_CAP:(focus_visible?570.0f:520.0f));')
        replace('FOCUS_CAP','610.0f' if policy>=19 or policy==17 else '590.0f')
        if policy>=18:
            replace('post_rel>=120.0f)','post_rel>=80.0f)')
            replace('local_fast_ticks>=40U?','local_fast_ticks>=(focus_final && focus_visible?26U:40U)?')
        if policy>=19:
            # Preserve the stricter L setting for any observed odometry drift.
            replace('steering+=clamp_float(2.2f*route_heading.rate_dps,-22.0f,22.0f);',
                    'steering+=clamp_float((focus_final && !right_boundary && !middle_odo_uncertain && !segment_launch_uncertain?1.0f:2.2f)*route_heading.rate_dps,-22.0f,22.0f);')
    if policy>=20:
        # Only R final: try a small reflectance target shift onto the
        # observable shoulder with the preceding control unchanged.
        replace('float shoulder=0.0f*focus_window;',
                'float shoulder=(focus_final && right_boundary?R_SHOULDER:0.0f)*focus_window;')
        replace('R_SHOULDER', '8.0f' if policy==20 else ('14.0f' if policy==21 else '18.0f'))
        if policy>=21:
            replace('focus_final && !right_boundary && !middle_odo_uncertain && !segment_launch_uncertain?1.0f:2.2f',
                    '(focus_final && right_boundary) || (focus_final && !right_boundary && !middle_odo_uncertain && !segment_launch_uncertain)?1.0f:2.2f')
    return source

def patch_global_speed(source,policy):
    """Candidates after focused straight policy 20. Only front controller."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1:
            raise RuntimeError(f"Global speed anchor {a[:100]!r}: count={source.count(a)}")
        source=source.replace(a,b)
    # A good course marker qualifies the loop phase; optical and measured
    # motion consistency qualify acceleration, not any true XY coordinate.
    replace('unsigned local_fast_ticks=0; float local_fast_add=0;',
        'unsigned local_fast_ticks=0; float local_fast_add=0; unsigned curve_fast_ticks=0; float curve_fast_ratio=0;')
    replace('local_fast_ticks=0;local_fast_add=0;late_t6_uncertain=false;',
        'local_fast_ticks=0;local_fast_add=0;curve_fast_ticks=0;curve_fast_ratio=0;late_t6_uncertain=false;')
    replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
        """        bool curve_small=route_enabled && route_lap_tracking &&
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
            odometry.distance_mm-route_lap_start_mm>=100.0f &&
            fabsf(route_lap_yaw_deg)<260.0f;
        bool curve_large=route_enabled && ((route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE) ||
                  (route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && !route_corner.final_done));
        bool curve_clear=!recovery && recovery_resume_hrt==0U && !route_settling && !route_partial &&
           route_cross.status==EDGE_ACQUIRED && !blue_left && !blue_right &&
           !blue_assist_active && !blue_junction_override && !boundary_lost &&
           !transition_uncertain && !both_dark_uncertain && !opposite &&
           (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>CURVE_CONTRAST &&
           fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<CURVE_RATE_RESIDUAL;
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);""")
    replace('CURVE_CONTRAST','30.0f' if policy==23 else '25.0f')
    replace('CURVE_RATE_RESIDUAL','2.5f' if policy==23 else '3.5f')
    if policy in (24,25,26,28,29):
        # Blend known approximate small-circle curvature with local optics.
        # The feedforward disappears when color/line evidence is uncertain.
        # Base speed is still selected by the optical PID and recovery gates.
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
           """        if(curve_small && curve_clear && fabsf(error)<26.0f &&
                fabsf(derivative_filtered)<400.0f){
            float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/CURVE_RADIUS;
            steering=FEEDBACK_KEEP*steering+FF_WEIGHT*ff;
        }
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
        replace('CURVE_RADIUS', '240.0f' if policy in (24,25,28) else '260.0f')
        replace('FEEDBACK_KEEP', '.75f' if policy in (24,25,28) else '.90f')
        replace('FF_WEIGHT', '.65f' if policy in (24,25,28) else '.45f')
    if policy in (25,26,28,29):
        replace('        float steering_limit = MAX_STEERING;',
          """        if(curve_small && curve_clear && matched && abs_error<18.0f &&
             fabsf(derivative_filtered)<200.0f)
            base_speed=base_speed>CURVE_BASE?base_speed:CURVE_BASE;
        float steering_limit = MAX_STEERING;""")
        assert source.count('CURVE_BASE')==2; source=source.replace('CURVE_BASE','120' if policy in (25,26) else '135')
    replace('        /* Curvature-preserving speed boost: use observable expected edge',
        """        /* Secondary curve-local speed increment. On uncertain evidence
         * return immediately to the frozen prior command. Scale both wheels
         * by one ratio, not a common additive increment that flattens turns. */
        bool curve_fast_ok=(curve_small || curve_large) && curve_clear &&
            fabsf(odometry.curvature_per_m)<9.0f &&
            fabsf(route_heading.rate_dps)<52.0f && abs_error<CURVE_ERR &&
            fabsf(derivative_filtered)<CURVE_DERIV && left_speed>0 && right_speed>0;
        if(curve_fast_ok){if(curve_fast_ticks<CURVE_TICKS)++curve_fast_ticks;}
        else curve_fast_ticks=0;
        float curve_fast_want=curve_fast_ticks>=CURVE_TICKS?CURVE_RATIO*
           clamp_float((CURVE_ERR-abs_error)/12.0f,0,1):0;
        curve_fast_ratio=fminf(curve_fast_want,curve_fast_ratio+1.8f*dt);
        float curve_fast_hi=(float)(left_speed>right_speed?left_speed:right_speed);
        float curve_fast_mul=fminf(1.0f+curve_fast_ratio,CURVE_CAP/fmaxf(curve_fast_hi,1.0f));
        if(curve_fast_mul>1.0f){left_speed=(int32_t)(left_speed*curve_fast_mul+.5f);
                                right_speed=(int32_t)(right_speed*curve_fast_mul+.5f);}
        /* Curvature-preserving speed boost: use observable expected edge""")
    assert source.count('CURVE_ERR')==2
    source=source.replace('CURVE_ERR','26.0f' if policy==23 else '32.0f')
    replace('CURVE_DERIV','280.0f' if policy==23 else '380.0f')
    # both occurrences of CURVE_TICKS are intentional
    assert source.count('CURVE_TICKS')==2
    source=source.replace('CURVE_TICKS','14U' if policy==23 else '8U')
    replace('CURVE_RATIO', '.30f' if policy in (23,24) else ('.45f' if policy in (25,26,27) else '.60f'))
    replace('CURVE_CAP','285.0f' if policy<=26 else '320.0f')
    return source

def patch_small_loop(source,policy):
    """Use both sensor shoulders when the small-circle stripe is underneath."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1:
            raise RuntimeError(f"Small loop anchor {a[:100]!r}: count={source.count(a)}")
        source=source.replace(a,b)
    replace('        const bool transition_uncertain =',
      """        float center_lap=fabsf(route_lap_yaw_deg);
        bool center_phase=route_enabled && route_lap_tracking &&
          route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
          route_cross.status==EDGE_ACQUIRED && !route_settling && !route_partial &&
          odometry.distance_mm-route_lap_start_mm>=100.0f &&
          center_lap>=CENTER_START && center_lap<CENTER_END &&
          !recovery && recovery_resume_hrt==0U && !blue_left && !blue_right;
        float center_mix=center_phase?fminf(clamp_float((center_lap-CENTER_START)/25.0f,0,1),
            clamp_float((CENTER_END-center_lap)/30.0f,0,1)):0.0f;
        /* In this known single-line curve the two sensors may straddle
         * the stripe. Evidence requires a dark shoulder or two measured
         * grays distinct from calibrated white; white/white stays lost. */
        float center_min=fminf(normalized_left,normalized_right);
        float center_max=fmaxf(normalized_left,normalized_right);
        bool center_evidence=center_phase && center_max>=45.0f &&
            (center_min<65.0f || (center_min<85.0f && center_max<87.0f)) &&
            (normalized_left+normalized_right)<170.0f;
        const bool transition_uncertain =""")
    assert source.count('CENTER_START')==2 and source.count('CENTER_END')==2
    source=source.replace('CENTER_START','15.0f' if policy!=33 else '30.0f').replace('CENTER_END','245.0f' if policy!=34 else '220.0f')
    replace('fabsf(normalized_left - normalized_right) < LINE_SIDE_MIN_CONTRAST;',
        'fabsf(normalized_left - normalized_right) < LINE_SIDE_MIN_CONTRAST && !(center_evidence && center_mix>.35f);')
    replace('''(line_state == LINE_STATE_BOTH_WHITE ||
             transition_uncertain_ticks >= LINE_TRANSITION_HOLD_TICKS);''',
        '''((line_state == LINE_STATE_BOTH_WHITE && !(center_evidence && center_mix>.35f)) ||
             transition_uncertain_ticks >= LINE_TRANSITION_HOLD_TICKS);''')
    replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
       """        if(center_evidence && !boundary_lost && !transition_uncertain){
            float center_error=.5f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;
            error=(1.0f-center_mix)*error+center_mix*center_error;
            last_reliable_error=error;
        }
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);""")
    replace('        float steering_limit = MAX_STEERING;',
       """        if(center_evidence && center_mix>.45f && !boundary_lost && !both_dark_uncertain &&
              fabsf(derivative_filtered)<450.0f && abs_error<35.0f){
            float target=CENTER_V*clamp_float((45.0f-abs_error)/15.0f,.65f,1.0f);
            base_speed=(int32_t)fmaxf(base_speed,100.0f+(target-100.0f)*center_mix);
        }
        float steering_limit = MAX_STEERING;""")
    replace('CENTER_V','130.0f' if policy==30 else ('150.0f' if policy in (31,33,34) else '165.0f'))
    replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
       """        if(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain){
            float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/CENTER_R;
            float center_steer=ff+CENTER_KP*error+CENTER_KD*derivative_filtered;
            steering=(1.0f-center_mix)*steering+center_mix*center_steer;
        }
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
    replace('CENTER_R','240.0f' if policy in (30,31,32) else '260.0f')
    replace('CENTER_KP','1.2f' if policy in (30,31,32) else '1.6f')
    replace('CENTER_KD','.04f' if policy in (30,31,32) else '.06f')
    return source

def patch_entry_qualified_loop(source,policy):
    # The small circle has NEGATIVE yaw in canonical course coordinates.
    # The overlap entry can briefly yaw the other way, particularly at
    # shorter sensor mount lengths. Do not enable center following until
    # the intended small-circle turn has actually developed.
    old='float center_lap=fabsf(route_lap_yaw_deg);'
    assert source.count(old)==1
    source=source.replace(old,'float center_lap=-route_lap_yaw_deg;')
    start={35:25.0,36:40.0,37:40.0,38:55.0}[policy]
    end=260.0 if policy==37 else 245.0
    for old,new in [
        ('center_lap>=15.0f && center_lap<245.0f',f'center_lap>={start:.1f}f && center_lap<{end:.1f}f'),
        ('(center_lap-15.0f)/25.0f',f'(center_lap-{start:.1f}f)/25.0f'),
        ('(245.0f-center_lap)/30.0f',f'({end:.1f}f-center_lap)/30.0f'),
        ('''odometry.distance_mm-route_lap_start_mm>=100.0f &&
          center_lap''', '''odometry.distance_mm-route_lap_start_mm>=230.0f &&
          center_lap''')]:
        assert source.count(old)==1,old
        source=source.replace(old,new)
    return source

def patch_initial_speed(source,policy):
    # Requalify an initial straight from current optics rather than
    # treating an uncertain start as a permanent speed penalty.
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1:raise RuntimeError(f"Initial anchor {a[:100]!r}: count={source.count(a)}")
        source=source.replace(a,b)
    replace('        bool curve_small=route_enabled && route_lap_tracking &&',
      """        bool launch_fast_zone=route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
          route_corner.initial_count==0U && !route_corner.turning &&
          odometry.distance_mm>=250.0f && odometry.distance_mm<1700.0f;
        bool launch_optical=launch_fast_zone && !recovery && recovery_resume_hrt==0U &&
          !route_settling && !route_partial && !blue_left && !blue_right &&
          !opposite && !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
          (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>=40.0f &&
          fabsf(odometry.curvature_per_m)<1.4f;
        bool curve_small=route_enabled && route_lap_tracking &&""")
    if policy in (39,40,41,43):
        replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
            """        if(launch_optical){
            error=sign*((normalized_left+normalized_right)-100.0f)*0.5f;
        }
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);""")
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            """        if(launch_optical)
            steering+=clamp_float(LAUNCH_DAMP*route_heading.rate_dps,-22.0f,22.0f);
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
        replace('LAUNCH_DAMP','1.0f' if policy==39 else ('2.2f' if policy in (40,41) else '3.2f'))
    if policy in (39,40,41,42):
        replace('(focus_visible && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<0.8f)',
            '((focus_visible || launch_optical) && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<0.8f)')
        replace('float local_cap=(focus_final && focus_visible?610.0f:(focus_visible?570.0f:520.0f));',
            'float local_cap=(launch_optical?LAUNCH_CAP:(focus_final && focus_visible?610.0f:(focus_visible?570.0f:520.0f)));')
        replace('LAUNCH_CAP','570.0f' if policy in (39,40) else '610.0f')
        replace('local_fast_add+(focus_final && focus_visible?460.0f:220.0f)*dt',
            'local_fast_add+((focus_final && focus_visible)||launch_optical?460.0f:220.0f)*dt')
    if policy==41:
        # A confirmed turn can also accelerate proportionally, leaving
        # the low-evidence recovery and both 90-degree gates untouched.
        replace('bool curve_fast_ok=(curve_small || curve_large) && curve_clear &&',
            'bool curve_fast_ok=(curve_small || curve_large || (route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.turning)) && curve_clear &&')
    return source

def patch_landmark_ff(source,policy):
    """Local feedforward from completed, observed course events; never true pose."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Landmark anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    replace('unsigned curve_fast_ticks=0; float curve_fast_ratio=0;',
            'unsigned curve_fast_ticks=0; float curve_fast_ratio=0; float ff_anchor_mm=0; unsigned ff_anchor_event=0;')
    replace('curve_fast_ticks=0;curve_fast_ratio=0;late_t6_uncertain=false;',
            'curve_fast_ticks=0;curve_fast_ratio=0;ff_anchor_mm=0;ff_anchor_event=0;late_t6_uncertain=false;')
    replace('                if (event.edge_changed) {',
            '''                if (event.edge_changed) {
                    ff_anchor_mm=odometry.distance_mm;
                    ff_anchor_event=event.event_number;''')
    replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
            '''        /* Start only after confirmed event 2 or 7. Fuse observed direction
         * with a provisional radius and bounded local travel. No FF while the
         * line is ambiguous, during a crossing, or approaching the next marker. */
        float ff_rel=odometry.distance_mm-ff_anchor_mm;
        bool ff_arc=(ff_anchor_event==2U && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE) ||
            (ff_anchor_event==7U && route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && !route_corner.final_done);
        float ff_window=ff_arc?fminf(clamp_float((ff_rel-100.0f)/120.0f,0,1),
                            clamp_float((960.0f-ff_rel)/180.0f,0,1)):0;
        float ff_sign=right_boundary?-1.0f:1.0f;
        bool ff_ok=ff_window>0 && curve_clear && !opposite && !boundary_lost &&
            ff_sign*route_heading.rate_dps< -4.0f &&
            fabsf(route_heading.rate_dps)<48.0f && fabsf(error)<26.0f &&
            fabsf(derivative_filtered)<330.0f;
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);''')
    # Steering uses lane feedback plus bounded feedforward. Keep the
    # original small-loop policy and the original safety/sequence logic.
    gain={48:.30,49:.50,50:.70,51:.50,52:.50,53:.35,54:.55,55:.30}[policy]
    keep={48:.90,49:.85,50:.80,51:.85,52:.85,53:.90,54:.85,55:.95}[policy]
    v={48:0,49:0,50:0,51:150,52:175,53:180,54:195,55:165}[policy]
    if v:
        replace('        float steering_limit = MAX_STEERING;',
                f'''        if(ff_ok && fabsf(error)<19.0f && fabsf(derivative_filtered)<225.0f)
            base_speed=(int32_t)fmaxf(base_speed,100.0f+({v}.0f-100.0f)*ff_window);
        float steering_limit = MAX_STEERING;''')
    replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            f'''        if(ff_ok){{
            float ff=ff_sign*base_speed*72.0f/(ff_anchor_event==2U?520.0f:620.0f);
            steering=(1.0f-ff_window*(1.0f-{keep:.2f}f))*steering+
                ff_window*{gain:.2f}f*ff;
        }}
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */''')
    return source

def patch_landmark_fast(source,policy):
    """Small-loop speed or turn/straight refinements from physical anchors."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Landmark fast anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    if policy in (56,57,58,59):
        v=185 if policy in (56,57) else 200
        replace('float target=165.0f*clamp_float','float target='+str(v)+'.0f*clamp_float')
    if policy in (60,61,62,63):
        # Add a bounded curve boost only after a physical 90 degree corner
        # onset has been recognized following the intervening straight.
        replace('bool curve_fast_ok=(curve_small || curve_large) && curve_clear &&',
                '''bool ff_second_turn=route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
              route_corner.initial_count==1U && route_corner.turning && first_corner_mm>0 &&
              odometry.distance_mm-first_corner_mm>1000.0f &&
              (right_boundary?1.0f:-1.0f)*route_heading.rate_dps>8.0f;
        bool curve_fast_ok=(curve_small || curve_large || ff_second_turn) && curve_clear &&''')
        if policy in (62,63):
            # Stronger window for later straight after first corner,
            # still fully checked by the existing optical confidence gate.
            replace('local_fast_add+(focus_final && focus_visible?460.0f:220.0f)*dt',
               'local_fast_add+(focus_visible?460.0f:220.0f)*dt')
    return source

def patch_straight_anchor(source,policy):
    """Short-horizon straight heading anchor learned only from visible line."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Straight anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    replace('unsigned ff_anchor_event=0;',
            'unsigned ff_anchor_event=0; unsigned straight_ticks=0; float straight_yaw=0,straight_add=0; int straight_prev_zone=0;')
    replace('ff_anchor_event=0;late_t6_uncertain=false;',
            'ff_anchor_event=0;straight_ticks=0;straight_yaw=0;straight_add=0;straight_prev_zone=0;late_t6_uncertain=false;')
    mode={64:1,65:1,66:1,67:3,68:2,69:3,70:3,71:2}[policy]
    replace('        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);',
            f'''        int straight_zone=0;
        float straight_rel=0,straight_window=0;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && !route_corner.turning){{
            if(({mode}&1) && route_corner.initial_count==0U && odometry.distance_mm>250.0f){{
                straight_zone=1; straight_rel=odometry.distance_mm;
                straight_window=clamp_float((1500.0f-straight_rel)/250.0f,0,1);
            }}else if(({mode}&2) && route_corner.initial_count==1U && first_corner_mm>0){{
                straight_zone=2;straight_rel=odometry.distance_mm-first_corner_mm;
                if(straight_rel>140.0f)straight_window=clamp_float((1000.0f-straight_rel)/260.0f,0,1);
            }}
        }}
        bool straight_valid=straight_window>0 && matched && !recovery && !opposite &&
            recovery_resume_hrt==0 && !route_settling && !route_partial &&
            !blue_left && !blue_right && !blue_junction_override && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && route_cross.status!=EDGE_CROSSING &&
            (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>65.0f &&
            fabsf(error)<12.0f && fabsf(route_heading.rate_dps)<7.0f &&
            fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.5f &&
            fabsf(odometry.curvature_per_m)<1.0f;
        if(!straight_valid || straight_zone!=straight_prev_zone)straight_ticks=0;
        straight_prev_zone=straight_zone;
        if(straight_valid){{
            if(straight_ticks==0) straight_yaw=route_heading.yaw_deg;
            if(straight_ticks<25U){{
                straight_yaw+=remainderf(route_heading.yaw_deg-straight_yaw,360.0f)/(straight_ticks+1U);
                ++straight_ticks;
            }}else {{
                straight_yaw-=clamp_float(error*.4f,-2.0f,2.0f)*dt;
                if(fabsf(remainderf(route_heading.yaw_deg-straight_yaw,360.0f))>5.0f)straight_ticks=0;
            }}
        }}
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);''')
    if policy in (65,66,67,69,70,71):
        gain=3.0 if policy in (65,67,69,71) else 5.0
        replace('        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
                f'''        if(straight_valid && straight_ticks>=25U)
            steering+=straight_window*clamp_float({gain:.1f}f*remainderf(route_heading.yaw_deg-straight_yaw,360.0f)+
                 1.0f*route_heading.rate_dps,-22.0f,22.0f);
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */''')
    cap=310 if policy in (64,65,68,69,71) else 365
    replace('        /* Secondary curve-local speed increment.',
            f'''        float straight_hi=(float)fmaxf(left_speed,right_speed);
        float straight_want=straight_valid && straight_ticks>=25U && left_speed>0 && right_speed>0 &&
              fabsf(derivative_filtered)<190.0f && fabsf(steering)<22.0f?
            fmaxf(0,{cap}.0f-straight_hi)*straight_window*clamp_float((12.0f-abs_error)/7.0f,0,1):0;
        straight_add=fminf(straight_want,straight_add+300.0f*dt);
        float straight_mul=1.0f+straight_add/fmaxf(1,straight_hi);
        left_speed=(int32_t)(left_speed*straight_mul+.5f);
        right_speed=(int32_t)(right_speed*straight_mul+.5f);
        /* Secondary curve-local speed increment.''')
    return source

def patch_extra_arc(source,policy):
    """Additional small-loop and outer arc acceleration trial."""
    v=185 if policy in (72,73) else 200
    a='float target=165.0f*clamp_float'; assert source.count(a)==1
    source=source.replace(a,f'float target={v}.0f*clamp_float')
    return source

def patch_conservative_speed(source,policy):
    """Conservative speed changes only; retain the existing sequence and recovery."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Conservative anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    if policy in (76,77,78,79,80,81):
        # Preserve actual wheel differential room in a well-observed arc.
        # Apply a temporary command envelope only while trusted local phase
        # and direct optical evidence exist. On uncertainty original cap.
        use_center=policy in (76,77,78,80,81)
        use_outer=policy in (79,80,81)
        arc_cap=260 if policy in (76,79,80) else 285
        center='(center_evidence && center_mix>.45f && !boundary_lost && !both_dark_uncertain && !transition_uncertain && !recovery && recovery_resume_hrt==0 && fabsf(derivative_filtered)<350.0f && abs_error<28.0f)' if use_center else 'false'
        outer='(ff_ok && fabsf(error)<19.0f && fabsf(derivative_filtered)<225.0f)' if use_outer else 'false'
        replace('        float steering_limit = MAX_STEERING;',
            f'''        int32_t local_wheel_max=({center} || {outer})?{arc_cap}:MAX_WHEEL_SPEED;
        float steering_limit = MAX_STEERING;''')
        replace('(float)MAX_WHEEL_SPEED - (float)base_speed;', '(float)local_wheel_max - (float)base_speed;')
        replace('        left_speed = clamp_speed(left_speed);\n        right_speed = clamp_speed(right_speed);',
                '        left_speed = clamp_int32(left_speed,MIN_WHEEL_SPEED,local_wheel_max);\n        right_speed = clamp_int32(right_speed,MIN_WHEEL_SPEED,local_wheel_max);')
        if policy in (78,81):
            replace('float target=200.0f*clamp_float','float target=215.0f*clamp_float')
    if policy in (82,83,84,85,86,87,88,89):
        # Never alter steering, only scale both commands together. Start after
        # a confirmed clear boundary, with margin well before any next turn.
        # Final approach before blue: event 8 completed but observe straight
        # first. Last-blue approach always preserves red detection/taper.
        start=policy in (84,85,86,87,89)
        final=policy in (82,83,86,87,88,89)
        startR=policy in (85,87)
        v=280 if policy in (82,84,85,86) else (320 if policy in (83,87,88) else 365)
        replace('int straight_prev_zone=0;', 'int straight_prev_zone=0; unsigned extra_ticks=0; float extra_add=0; int extra_zone_prev=0;')
        replace('straight_prev_zone=0;late_t6_uncertain=false;', 'straight_prev_zone=0;extra_ticks=0;extra_add=0;extra_zone_prev=0;late_t6_uncertain=false;')
        start_expr='right_boundary' if startR else 'true'
        replace('        /* Secondary curve-local speed increment.',
            f'''        int extra_zone=0; float extra_window=0;
        if({str(start).lower()} && {start_expr} && route_enabled &&
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U &&
            !route_corner.turning && odometry.distance_mm>=300.0f){{
            extra_zone=1;
            extra_window=clamp_float((1250.0f-odometry.distance_mm)/300.0f,0,1);
        }}
        if({str(final).lower()} && route_enabled && route_seq.state==ROUTE_SEQ_DONE &&
            route_corner.final_done && final_corner_mm>0 && route_cross.status==EDGE_ACQUIRED){{
            float rel=odometry.distance_mm-final_corner_mm;
            if(!lr_final_blue_seen && rel>220.0f){{
                extra_zone=2;extra_window=clamp_float((520.0f-rel)/160.0f,0,1);
            }}
            if(lr_final_blue_seen && post_rel>90.0f){{
                extra_zone=3;extra_window=clamp_float((650.0f-post_rel)/200.0f,0,1);
            }}
        }}
        bool extra_ok=extra_window>0 && matched && !recovery && recovery_resume_hrt==0 &&
            !route_settling && !route_partial && !blue_left && !blue_right && !blue_junction_override &&
            !boundary_lost && !transition_uncertain && !both_dark_uncertain && !opposite &&
            route_cross.status!=EDGE_CROSSING &&
            (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>70.0f &&
            abs_error<10.0f && fabsf(derivative_filtered)<150.0f && fabsf(steering)<20.0f &&
            fabsf(odometry.curvature_per_m)<.65f && fabsf(route_heading.rate_dps)<6.0f &&
            fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.2f &&
            left_speed>0 && right_speed>0;
        if(extra_zone!=extra_zone_prev || !extra_ok)extra_ticks=0;
        extra_zone_prev=extra_zone;
        if(extra_ok && extra_ticks<25U)++extra_ticks;
        float extra_hi=(float)fmaxf(left_speed,right_speed);
        float extra_want=extra_ticks>=25U?fmaxf(0,{v}.0f-extra_hi)*extra_window*
            clamp_float((10.0f-abs_error)/6.0f,0,1):0;
        extra_add=fminf(extra_want,extra_add+250.0f*dt);
        float extra_mul=1.0f+extra_add/fmaxf(1,extra_hi);
        left_speed=(int32_t)(left_speed*extra_mul+.5f);
        right_speed=(int32_t)(right_speed*extra_mul+.5f);
        /* Secondary curve-local speed increment.''')
    return source

def patch_center_speed(source,policy):
    """Proportional scaling of both wheel commands in a confirmed small-loop interior."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Center speed anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    replace('unsigned curve_fast_ticks=0; float curve_fast_ratio=0;', 'unsigned curve_fast_ticks=0; float curve_fast_ratio=0; unsigned center_fast_ticks=0; float center_fast_ratio=0;')
    replace('curve_fast_ticks=0;curve_fast_ratio=0;', 'curve_fast_ticks=0;curve_fast_ratio=0;center_fast_ticks=0;center_fast_ratio=0;')
    ratio={90:.20,91:.35,92:.50,93:.35,94:.45,95:.65,96:.25,97:.40,98:.50,99:.35}[policy]
    cap=300 if policy in (90,91,96) else 340
    minmix=.70 if policy not in (93,94,95,99) else .50
    resid=3.0 if policy not in (94,95,99) else 3.8
    err=20 if policy not in (94,95,99) else 26
    replace('        /* Secondary curve-local speed increment.',
        f'''        /* Extra speed only while a verified small-loop line is under both sensors,
         * with intended yaw direction, not at a blue junction. Preserve wheel-speed ratio. */
        bool center_fast_ok=center_evidence && center_mix>{minmix:.2f}f && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && !recovery && recovery_resume_hrt==0 &&
            !route_settling && !route_partial && !blue_left && !blue_right &&
            route_cross.status==EDGE_ACQUIRED && fabsf(odometry.curvature_per_m)<7.0f &&
            (right_boundary?-1.0f:1.0f)*route_heading.rate_dps>12.0f &&
            fabsf(route_heading.rate_dps)<65.0f &&
            fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<{resid:.1f}f &&
            abs_error<{err}.0f && fabsf(derivative_filtered)<260.0f &&
            left_speed>0 && right_speed>0;
        if(center_fast_ok){{if(center_fast_ticks<12U)++center_fast_ticks;}}
        else center_fast_ticks=0;
        float center_want=center_fast_ticks>=12U?{ratio:.2f}f*center_mix*clamp_float(({err}.0f-abs_error)/10.0f,0,1):0;
        center_fast_ratio=fminf(center_want,center_fast_ratio+1.2f*dt);
        float center_hi=fmaxf(left_speed,right_speed);
        float center_mul=fminf(1.0f+center_fast_ratio,{cap}.0f/fmaxf(1,center_hi));
        if(center_mul>1.0f){{left_speed=(int32_t)(left_speed*center_mul+.5f);
                           right_speed=(int32_t)(right_speed*center_mul+.5f);}}
        /* Secondary curve-local speed increment.''')
    return source

def patch_cross1_guard(source,policy):
    """Maintain fixed total time/travel bound, allow slow optical recovery before failing event 1."""
    gap=250000 if policy==100 else (350000 if policy==101 else 450000)
    old='gap_us = LR_CROSS1_GAP;'
    assert source.count(old)==1
    return source.replace(old,f'''/* On a brief all-white sample at this observed crossing, retain the
                     * ordinary low-speed recovery; never count the crossing until
                     * three real target-edge samples, and never reset total bounds. */
                    gap_us = {gap}U;''')

def patch_adaptive_ff(source,policy):
    """Re-estimate bounded local curvature from actual motion under direct optical confidence."""
    def replace(a,b):
        nonlocal source
        if source.count(a)!=1: raise RuntimeError(f"Adaptive anchor {a[:100]!r} count={source.count(a)}")
        source=source.replace(a,b)
    replace('unsigned ff_anchor_event=0;', 'unsigned ff_anchor_event=0; float ff_trim=1.0f; unsigned ff_fit_ticks=0;')
    replace('ff_anchor_event=0;straight_ticks=0;', 'ff_anchor_event=0;ff_trim=1.0f;ff_fit_ticks=0;straight_ticks=0;')
    replace('ff_anchor_event=event.event_number;', 'ff_anchor_event=event.event_number;ff_trim=1.0f;ff_fit_ticks=0;')
    limit=.12 if policy in (110,114) else (.20 if policy in (111,113,115) else .30)
    gain=.45 if policy in (110,111,114,115) else .70
    replace('        if(ff_ok){\n            float ff=ff_sign*base_speed*72.0f/(ff_anchor_event==2U?520.0f:620.0f);',
        f'''        bool ff_fit_ok=ff_ok && abs_error<15.0f && fabsf(derivative_filtered)<180.0f &&
             fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.8f &&
             odometry.linear_speed_mm_s>55.0f;
        float ff_nominal_radius=ff_anchor_event==2U?520.0f:620.0f;
        if(ff_fit_ok){{
            float measured_ratio=fabsf(route_heading.rate_dps)*.01745329252f*
                   ff_nominal_radius/fmaxf(odometry.linear_speed_mm_s,1.0f);
            ff_trim+=dt/(.40f+dt)*(clamp_float(measured_ratio,{1-limit:.2f}f,{1+limit:.2f}f)-ff_trim);
            if(ff_fit_ticks<18U)++ff_fit_ticks;
        }}else{{
            /* Loss of agreement or optical confidence discards the old fit.
             * No growing absolute heading/position integral enters this trim. */
            ff_trim=1.0f; ff_fit_ticks=0;
        }}
        if(ff_ok){{
            float correction=ff_fit_ticks>=18U?1.0f+{gain:.2f}f*(ff_trim-1.0f):1.0f;
            float ff=ff_sign*base_speed*72.0f/ff_nominal_radius*correction;''')
    if policy in (113,115):
        # Learn a bounded small-circle correction only inside the observed
        # loop; this is independent of the previous outer-arc anchor fit.
        replace('unsigned ff_fit_ticks=0;', 'unsigned ff_fit_ticks=0; float center_trim=1.0f; unsigned center_fit_ticks=0;')
        replace('ff_fit_ticks=0;straight_ticks=0;', 'ff_fit_ticks=0;center_trim=1.0f;center_fit_ticks=0;straight_ticks=0;')
        old='float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/240.0f;\n            float center_steer='
        assert source.count(old)==1
        source=source.replace(old,'''float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/240.0f;
            if(center_mix>.7f && abs_error<16.0f && fabsf(derivative_filtered)<220.0f &&
                fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.8f &&
                odometry.linear_speed_mm_s>55.0f){
                float cur=fabsf(route_heading.rate_dps)*.01745329252f*240.0f/fmaxf(odometry.linear_speed_mm_s,1);
                center_trim+=dt/(.4f+dt)*(clamp_float(cur,.85f,1.15f)-center_trim);
                if(center_fit_ticks<18U)++center_fit_ticks;
            }else {center_trim=1.0f;center_fit_ticks=0;}
            if(center_fit_ticks>=18U)ff*=1.0f+.45f*(center_trim-1.0f);
            float center_steer=''')
        # Reset at any invalid loop evidence, before applying steering.
        replace('        if(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain){\n            float ff=',
                '        if(!(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain)){center_trim=1;center_fit_ticks=0;}\n        if(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain){\n            float ff=')
    return source
