"""Simulation-only candidates. No ground truth or absolute course pose used by control."""
VARIANTS=("lap-margin","lap-margin-slow","lap-width","lap-width-slow","lap-width-fast","lap-width-fast-slow","lap-corridor","lap-corridor-slow","lap-final-center","lap-final-center-slow")
def patch_front(s,name):
    assert name in VARIANTS
    def edit(a,b):
        nonlocal s
        assert s.count(a)==1, (name,a,s.count(a))
        s=s.replace(a,b)
    edit('            if(route_lap_tracking && route_lap_clear &&\n               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE', 
         '''            bool lap_exit_window=route_lap_tracking && route_lap_clear &&
               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE || route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE);
            /* Treat a faint but physically blue RGB sample as additional evidence
               only on the armed return arm. Dark neutral RGB alone is not blue. */
            bool lap_bl=blue_left || (lap_exit_window && color_left.h_deg>=190 && color_left.h_deg<=265 &&
                color_left.s_pct>=10 && (int)sample_left.rgb.b-(int)sample_left.rgb.r>=20 &&
                normalized_left<85 && normalized_left>8);
            bool lap_br=blue_right || (lap_exit_window && color_right.h_deg>=190 && color_right.h_deg<=265 &&
                color_right.s_pct>=10 && (int)sample_right.rgb.b-(int)sample_right.rgb.r>=20 &&
                normalized_right<85 && normalized_right>8);
            if(route_lap_tracking && route_lap_clear &&
               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE''')
    edit('fabsf(route_lap_yaw_deg)>415.0f &&\n               odometry.distance_mm-route_lap_start_mm>1800.0f', 'fabsf(route_lap_yaw_deg)>390.0f &&\n               odometry.distance_mm-route_lap_start_mm>1550.0f')
    edit('(blue_left || blue_right) && (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE', '(lap_bl || lap_br) && (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE')
    edit('now_hrt,odometry.distance_mm,route_lap_yaw_deg,blue_left || blue_right,','now_hrt,odometry.distance_mm,route_lap_yaw_deg,lap_bl || lap_br,')
    edit('blue_left && (!route_lap_tracking || route_lap_clear), blue_right && (!route_lap_tracking || route_lap_clear)', 'lap_bl && (!route_lap_tracking || route_lap_clear), lap_br && (!route_lap_tracking || route_lap_clear)')
    # Extend cue search modestly ahead of return arm, not a blind edge swap.
    s=s.replace('>= ROUTE_LAP_MIN_MM','>= 820.0f').replace('>= ROUTE_LAP_MIN_DEG','>= 215.0f')
    s=s.replace('ROUTE_LAP_EXIT_MAX_AGE_US,ROUTE_LAP_EXIT_MAX_MM','1500000U,110.0f')
    # Disable optional curvature speed increments. Positive wheel ratios retained.
    edit('bool curve_fast_ok=(curve_small || curve_large)', 'bool curve_fast_ok=false && (curve_small || curve_large)')
    edit('bool arc_speed_ok=route_enabled && arc_sector', 'bool arc_speed_ok=false && route_enabled && arc_sector')
    slow=name.endswith('slow')
    edit('fabsf(route_lap_yaw_deg)>=238.0f && left_speed>0 && right_speed>0','left_speed>0 && right_speed>0')
    edit('120.0f/fmaxf(1.0f,hi)',('110.0f' if slow else '135.0f')+'/fmaxf(1.0f,hi)')
    a='        const pbio_error_t left_result = recovery_braking'
    edit(a,'''        /* Keep all junctions and turns conservative, regardless of optional
           speed requests. Margin is established before crossing begins. */
        if(route_enabled && !recovery && left_speed>0 && right_speed>0 &&
           (route_cross.status==EDGE_CROSSING || route_settling ||
            (ff_anchor_event>=2U && ff_anchor_event<=7U) ||
            route_corner.turning || blue_left || blue_right)){
            float cap=(route_cross.status==EDGE_CROSSING || blue_left || blue_right)?
                110.0f:CAP.0f;
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,cap/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
'''.replace('CAP','160' if slow else '185')+a)
    if name.startswith(('lap-width','lap-corridor','lap-final-center')):
        corridor=name.startswith('lap-corridor')
        final_center=name.startswith('lap-final-center')
        fast="fast" in name or corridor
        if fast:
            edit('unsigned arc_speed_ready=0;', 'unsigned width_stable_ticks=0;float width_speed_cap=0; unsigned arc_speed_ready=0;')
            edit('arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;', 'width_stable_ticks=0;width_speed_cap=0;arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;')
        # Center mode is opt-in only for middle of verified straight sections.
        # Start/finish ramps restore the expected edge well BEFORE upcoming markers.
        a='        const bool transition_uncertain ='
        edit(a,'''        float width_rel=0, width_window=0;
        if(route_enabled && route_cross.status!=EDGE_CROSSING && !route_settling &&
           !route_partial && !route_corner.turning && !blue_left && !blue_right &&
           !recovery && !blue_assist_active){
            if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U){
                width_rel=odometry.distance_mm;
                width_window=fminf(clamp_float((width_rel-180)/200,0,1),clamp_float((1050-width_rel)/300,0,1));
            }else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U && first_corner_mm>0){
                width_rel=odometry.distance_mm-first_corner_mm;
                width_window=fminf(clamp_float((width_rel-180)/200,0,1),clamp_float((800-width_rel)/250,0,1));
            }else if(route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen){
                width_rel=odometry.distance_mm-lr_last_blue_mm;
                width_window=fminf(clamp_float((width_rel-100)/200,0,1),clamp_float((650-width_rel)/250,0,1));
            }
        }
        bool width_seen=width_window>0 && center_max>=40 &&
            (center_min<65 || (center_min<85 && center_max<87)) &&
            normalized_left+normalized_right<170;
'''+a)
        s=s.replace('!(center_evidence && center_mix>.35f)','!((center_evidence && center_mix>.35f) || (width_seen && width_window>.35f))')
        a='        /* Start only after confirmed event 2 or 7.'
        edit(a,'''        if(width_seen && !boundary_lost && !transition_uncertain && !both_dark_uncertain){
            float width_error=.5f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;
            error=(1-width_window)*error+width_window*width_error;
            last_reliable_error=error;
        }
'''+a)
        # conservative centered-state speed, not accelerating if nearly white
        # Speed policy is inserted at actual motor command.
        a='        const pbio_error_t left_result = recovery_braking'
        edit(a,'''        if(width_seen && width_window>.75f && !boundary_lost && !transition_uncertain &&
           !both_dark_uncertain && !recovery && fabsf(error)<10 &&
           fabsf(route_heading.rate_dps)<5 && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.5f &&
           center_min<75 && center_max<88 && left_speed>0 && right_speed>0){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fmaxf(1.0f,210.0f/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
'''+a)
        if fast:
            edit('float width_error=.5f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;',
                 'float width_error=.33f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;')
            edit('        if(focus_visible){\n            steering+=', 
                 '        if(width_seen && width_window>.35f && !boundary_lost && !transition_uncertain){\n'
                 '            float width_steer=.85f*error+.035f*derivative_filtered+clamp_float(1.6f*route_heading.rate_dps,-25,25);\n'
                 '            steering=(1-width_window)*steering+width_window*width_steer;\n'
                 '        }\n        if(focus_visible && width_window<.1f){\n            steering+=')
            if corridor:
                edit('float width_error=.33f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;',
                    """/* Use signed difference over both sensors. Do not
                       chase the exact symmetric reading: a corridor is preferable.
                       Slow correction toward the planned edge returns with window. */
                    float width_diff=normalized_left-normalized_right;
                    float relaxed_diff=copysignf(fmaxf(0,fabsf(width_diff)-22.0f),width_diff);
                    float width_error=.10f*relaxed_diff*LINE_STEERING_POLARITY;""")
            a=s.index('        if(width_seen && width_window>.75f && !boundary_lost')
            b=s.index('        const pbio_error_t left_result',a)
            s=s[:a]+"""        /* Straight-only acceleration: no branch or centre/edge transition
           acceleration. Require sustained line and yaw evidence, ramp on and
           drop the cap immediately on loss or approach to the next corner. */
        bool width_fast_ok=width_seen && width_window>.85f && !boundary_lost &&
           !transition_uncertain && !both_dark_uncertain && !recovery &&
           recovery_resume_hrt==0U && fabsf(error)<12 && fabsf(derivative_filtered)<160 &&
           fabsf(route_heading.rate_dps)<6 &&
           fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.7f &&
           center_min<78 && center_max<90 && left_speed>0 && right_speed>0;
        if(width_fast_ok){if(width_stable_ticks<30U)++width_stable_ticks;}else width_stable_ticks=0U;
        if(width_window>0 && left_speed>0 && right_speed>0 && !recovery){
            float wanted=width_stable_ticks>=30U?CAP.0f:155.0f;
            width_speed_cap=fminf(wanted,fmaxf(width_speed_cap,155)+250*dt);
            float hi=fmaxf(left_speed,right_speed);
            /* Speed increase only in fully observed corridor. */
            float ratio=width_stable_ticks>=30U?width_speed_cap/fmaxf(1,hi):
                        fminf(1.0f,width_speed_cap/fmaxf(1,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }else width_speed_cap=0;
""".replace('CAP','280' if slow else '330')+s[b:]
            if corridor:
                edit('center_min<78 && center_max<90 && left_speed>0 && right_speed>0;',
                     'center_min<72 && center_max>=45 && left_speed>0 && right_speed>0;')
                edit('fabsf(route_heading.rate_dps)<6 &&','fabsf(route_heading.rate_dps)<8 &&')
                edit('float width_steer=.85f*error+.035f*derivative_filtered+clamp_float(1.6f*route_heading.rate_dps,-25,25);',
                     'float width_steer=.95f*error+.025f*derivative_filtered+clamp_float(1.8f*route_heading.rate_dps,-24,24);')
                edit('float wanted=width_stable_ticks>=30U?'+('280' if slow else '330')+'.0f:155.0f;', 'float wanted=width_stable_ticks>=30U?'+('320' if slow else '400')+'.0f:170.0f;')

        if final_center:
            edit('width_window=fminf(clamp_float((width_rel-100)/200,0,1),clamp_float((650-width_rel)/250,0,1));',
                 'width_window=clamp_float((width_rel-100)/220,0,1);')
            edit('        const pbio_error_t left_result = recovery_braking', '''        if(route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen && width_rel>760 &&
            left_speed>0 && right_speed>0 && !recovery){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,110.0f/fmaxf(1,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
        const pbio_error_t left_result = recovery_braking''')
    return s
