"""Host-only front controller candidates. Exact anchors protect against stale main source."""
def patch_front(source, policy):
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
