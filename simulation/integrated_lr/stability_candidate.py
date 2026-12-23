"""Simulation-only candidate patches. Firmware paths remain read-only.
Patch a temporary source copy; all feedback is from controller observations.
"""
def replace(s,a,b):
    if s.count(a)!=1: raise ValueError(f"candidate anchor {s.count(a)}: {a[:100]}")
    return s.replace(a,b)

def patch_front(source, variant):
    if variant == 'baseline':return source
    if variant in ('front-e','front-f','front-g','front-h'):return phase_candidate(source,variant)
    if variant in ('front-i','front-j','front-k','front-l','front-m'):return lap_candidate(source,variant)
    if variant in ('front-n','front-o','front-p','front-q'):return calibration_candidate(source,variant)
    if variant in ('front-s','front-t','front-u','front-v'):return crossing_candidate(source,variant)
    if variant in ('front-w','front-x','front-y'):return narrow_candidate(source,variant)
    # First blue must be traversed, not just momentarily misclassified.
    if variant in ('gate','front-a','front-b','front-c','front-d'):
        source=replace(source,'        bool route_partial = false;','        bool route_partial = false;\n        float cand_blue_entry_mm=0;')
        source=replace(source,'                route_edge_sequence_output_t event = route_edge_sequence_update(','''                bool cand_black_qualified=(route_seq.state!=ROUTE_SEQ_FIRST_BLUE_ACTIVE ||
                    odometry.distance_mm-cand_blue_entry_mm>=65.0f);
                route_edge_sequence_output_t event = route_edge_sequence_update(''')
        source=replace(source,'color_left.color == COLOR_CLASS_BLACK, color_right.color == COLOR_CLASS_BLACK);','cand_black_qualified && color_left.color == COLOR_CLASS_BLACK, cand_black_qualified && color_right.color == COLOR_CLASS_BLACK);')
        source=replace(source,'                if (event.edge_changed) {','                if (event.edge_changed) {\n                    if(event.event_number==3) cand_blue_entry_mm=odometry.distance_mm;')
    if variant in ('front-a','front-b','front-c','front-d'):
        # More time for a bounded low-speed search in the first crossing.
        source=replace(source,'                    gap_us = 450000U;','                    gap_us = 850000U; timeout_us += 400000U;')
        source=replace(source,'        bool recovery_braking = false;','''        if(route_enabled && !right_boundary && route_cross.status==EDGE_CROSSING && crossing_event==1U && !recovery){
            /* Preserve steering ratio while reducing speed in the crossing. */
            float hi=fmaxf(fabsf((float)left_speed),fabsf((float)right_speed));
            if(hi>95.0f){left_speed=(int32_t)(left_speed*95.0f/hi);right_speed=(int32_t)(right_speed*95.0f/hi);}
        }
        bool recovery_braking = false;''')
    if variant in ('front-b','front-c','front-d'):
        # For curve loss, do not keep a forward arc in one direction for all 3 s.
        # Two bounded pivot sweeps only after an initial arc fails.
        source=replace(source,'                right_speed = RECOVERY_SOFT_SPEED / 2 - correction;','''                right_speed = RECOVERY_SOFT_SPEED / 2 - correction;
                if(!right_boundary && recovery_us>=550000U){
                    if(recovery_us<1200000U){left_speed=correction;right_speed=-correction;}
                    else if(recovery_us<2400000U){left_speed=-correction;right_speed=correction;}
                    else {left_speed=correction;right_speed=-correction;}
                }''')
    if variant in ('front-c','front-d'):
        # At the measured overlap entrance, guide to the small loop when
        # the optical edge is ambiguous. Relative event travel only.
        source=replace(source,'            if (route_overlap_entry_update(&overlap_entry,', '''            if(!right_boundary && route_lap_tracking && !route_lap_clear && !recovery && visible &&
               route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
               odometry.distance_mm-cand_blue_entry_mm>=260.0f &&
               odometry.distance_mm-cand_blue_entry_mm<=470.0f &&
               route_lap_yaw_deg>=-28.0f && course_left<60.0f && course_right<95.0f){
                route_t2_branch_bias += 35.0f;
            }
            if (route_overlap_entry_update(&overlap_entry,''')
    if variant=='front-d':
        source=source.replace('odometry.distance_mm-cand_blue_entry_mm>=65.0f','odometry.distance_mm-cand_blue_entry_mm>=95.0f')
    return source

def patch_post(source, variant):
    if variant=='baseline':return source
    if variant in ('post-f','post-g','post-h','post-i'):return retry_candidate(source,variant)
    if variant in ('post-j','post-k','post-l','post-m'):return time_candidate(source,variant)
    if variant=='post-n':return time_candidate(source,'post-j')
    # Settled fine-angle correction uses measured yaw and encoder rates.
    # Pulse at a speed above plausible deadband, then brake/re-measure.
    start=source.index('static bool turn(Trial *c,')
    end=source.index('static bool move(Trial *c,',start)
    source=source[:start]+'''static bool turn(Trial *c,double delta,const char *label){
    stage(c,label,0);
    if(!stop(c))return false;
    double target=c->o.yaw+delta,start=c->o.t;
    for(int k=0;k<1200;k++){
        double e=target-c->o.yaw;
        double rate=(c->o.vr-c->o.vl)/TRACK;
        if(fabs(e)<RAD(1.25)){
            if(!stop(c))return false;
            e=target-c->o.yaw;
            if(fabs(e)<RAD(.40))return true;
            /* Use a short, bounded command above the hypothetical shaft
             * dead zone (12 deg/s body yaw ~10 deg/s shaft).
             * Actual pulse travel is checked after braking. */
            double duration=clip(fabs(e)/RAD(12.)*.85,.025,.12);
            double t=c->o.t;
            do{if(!step(c,0,copysign(RAD(12.),e)))return false;}
            while(c->o.t-t<duration && fabs(target-c->o.yaw)>RAD(.16));
            if(!stop(c))return false;
            if(fabs(target-c->o.yaw)<RAD(.40))return true;
        }else{
            double w=clip(4.8*e-.45*rate,-TURN_SPEED,TURN_SPEED);
            /* Do not allow the approach command to stick in the dead zone. */
            if(fabs(w)<RAD(9.) && fabs(e)>RAD(1.25))w=copysign(RAD(9.),e);
            if(!step(c,0,w))return false;
        }
        if(c->o.t-start>12)break;
    }
    return fail(c,"turn_timeout");
}
'''+source[end:]
    if variant in ('post-b','post-c','post-d','post-e'):
        shift={'post-b':15.,'post-c':20.,'post-d':15.,'post-e':18.}[variant]
        source=replace(source,'    double back=c->o.enc-c->last_anchor+PITCH/2-c->forward;',f'''    /* Offset toward the grid interior, away from the outside-corner cup.
     * Anchor remains the measured fourth line; no truth pose or cup sensor. */
    double back=c->o.enc-c->last_anchor+PITCH/2-c->forward;
    if(!strcmp(label,"back_into_goal_column"))back+={shift:.1f};''')
    if variant in ('post-d','post-e'):
        # Avoid duplicated stationarity calibrations during the same retry.
        # Retain the pre-measurement refresh and the one after retreat.
        source=replace(source,'        if(!refresh_bias(c)||!move(c,-back,"retry_back")||!refresh_bias(c))return false;',
                       '        if(!move(c,-back,"retry_back")||!refresh_bias(c))return false;')
        source=replace(source,'#define GRID_SPEED 40.0','#define GRID_SPEED 46.0')
    return source

def phase_candidate(source,variant):
    source=replace(source,'        bool route_partial = false;','        bool route_partial = false;\n        float cand_blue_entry_mm=0,cand_blue_entry_yaw=0;\n        unsigned cand_corner_ticks=0;')
    source=replace(source,'                route_edge_sequence_output_t event = route_edge_sequence_update(','''                bool cand_black_qualified=(route_seq.state!=ROUTE_SEQ_FIRST_BLUE_ACTIVE ||
                    odometry.distance_mm-cand_blue_entry_mm>=120.0f);
                route_edge_sequence_output_t event = route_edge_sequence_update(''')
    source=replace(source,'color_left.color == COLOR_CLASS_BLACK, color_right.color == COLOR_CLASS_BLACK);','cand_black_qualified && color_left.color == COLOR_CLASS_BLACK, cand_black_qualified && color_right.color == COLOR_CLASS_BLACK);')
    source=replace(source,'                if (event.edge_changed) {','                if (event.edge_changed) {\n                    if(event.event_number==3){cand_blue_entry_mm=odometry.distance_mm;cand_blue_entry_yaw=route_yaw;}')
    source=replace(source,'                if (corners_before == 0U && route_corner.initial_count == 1U)', '''                if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   odometry.distance_mm>1800 && ((now_hrt/10000U)%25U)==0)
                    syslog(LOG_NOTICE,"CAND_CORNER d=%ld n=%u yaw=%ld ref=%ld rate=%ld turn=%d",
                        (long)odometry.distance_mm,route_corner.initial_count,(long)route_corner.continuous_deg,
                        (long)route_corner.reference_deg,(long)route_yaw_rate,route_corner.turning);
                if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                    route_corner.initial_count==1U && odometry.distance_mm-first_corner_mm>950.0f &&
                    route_corner.continuous_deg-route_corner.reference_deg>=68.0f &&
                    route_corner.continuous_deg-route_corner.reference_deg<=120.0f &&
                    fabsf(route_yaw_rate)<16.0f && !blue_left && !blue_right &&
                    correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    if(++cand_corner_ticks>=6U){route_corner.initial_count=2;route_corner.turning=false;corner.second_90_complete=true;
                        syslog(LOG_NOTICE,"CAND second corner confirmed");}
                }else cand_corner_ticks=0;
                if (corners_before == 0U && route_corner.initial_count == 1U)''')
    if variant!='front-e':
        bias={'front-f':45.,'front-g':75.,'front-h':105.}[variant]
        source=replace(source,'            if (route_overlap_entry_update(&overlap_entry,',f'''            /* Anticipate the measured small-loop entry relative to first blue.
             * Only assist if observed local yaw lags the desired inward
             * direction, line is visible, no recovery. */
            if(!right_boundary && route_lap_tracking && !route_lap_clear && !recovery && visible &&
               route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
               odometry.distance_mm-cand_blue_entry_mm>=270.0f &&
               odometry.distance_mm-cand_blue_entry_mm<=470.0f &&
               remainderf(route_yaw-cand_blue_entry_yaw,360.0f)>8.0f &&
               route_yaw_rate>-15.0f){{
                route_t2_branch_bias += {bias:.1f}f;
            }}
            if (route_overlap_entry_update(&overlap_entry,''')
        source=replace(source,'        bool recovery_braking = false;','''        if(route_enabled && !right_boundary && route_lap_tracking && !route_lap_clear &&
            !recovery && odometry.distance_mm-cand_blue_entry_mm>=270.0f &&
            odometry.distance_mm-cand_blue_entry_mm<=470.0f){
            float hi=fmaxf(fabsf((float)left_speed),fabsf((float)right_speed));
            if(hi>115.0f){left_speed=(int32_t)(left_speed*115.0f/hi);right_speed=(int32_t)(right_speed*115.0f/hi);}
        }
        bool recovery_braking = false;''')
    return source

def lap_candidate(source,variant):
    source=phase_candidate(source,'front-e')
    limit={'front-i':265.,'front-j':280.,'front-k':300.,'front-l':280.,'front-m':280.}[variant]
    source=replace(source,'        float center_lap=-route_lap_yaw_deg;',f'''        float center_lap=-route_lap_yaw_deg;
        float cand_center_end=right_boundary?245.0f:{limit:.1f}f;''')
    source=replace(source,'center_lap>=40.0f && center_lap<245.0f','center_lap>=40.0f && center_lap<cand_center_end')
    source=replace(source,'(245.0f-center_lap)/30.0f','(cand_center_end-center_lap)/30.0f')
    if variant in ('front-l','front-m'):
        # Limit velocity only around the small-loop upper merge where the
        # two visible paths may diverge; keep center feedback enabled.
        cap=145 if variant=='front-l' else 115
        source=replace(source,'        bool recovery_braking = false;',f'''        if(route_enabled && !right_boundary && route_lap_tracking && !route_lap_clear &&
            !recovery && center_lap>=175.0f && center_lap<=285.0f){{
            float hi=fmaxf(fabsf((float)left_speed),fabsf((float)right_speed));
            if(hi>{cap:.1f}f){{left_speed=(int32_t)(left_speed*{cap:.1f}f/hi);right_speed=(int32_t)(right_speed*{cap:.1f}f/hi);}}
        }}
        bool recovery_braking = false;''')
    return source

def calibration_candidate(source,variant):
    source=phase_candidate(source,'front-e')
    cap={'front-n':.35,'front-o':.45,'front-p':.60,'front-q':.25}[variant]
    source=replace(source,'        /* Never allow the learned black/white span to collapse. */',f'''        /* Keep adaptive endpoints physically tied to the measured calibration.
         * A partially covered lens is not evidence that true black brightened.
         * The user reports modest room-light differences. */
        if(route_enabled){{
            float ls=saved_calibration.white_left-saved_calibration.black_left;
            float rs=saved_calibration.white_right-saved_calibration.black_right;
            adaptive_black_left=clamp_float(adaptive_black_left,saved_calibration.black_left-.15f*ls,saved_calibration.black_left+{cap}f*ls);
            adaptive_black_right=clamp_float(adaptive_black_right,saved_calibration.black_right-.15f*rs,saved_calibration.black_right+{cap}f*rs);
            adaptive_white_left=clamp_float(adaptive_white_left,saved_calibration.white_left-.15f*ls,saved_calibration.white_left+.15f*ls);
            adaptive_white_right=clamp_float(adaptive_white_right,saved_calibration.white_right-.15f*rs,saved_calibration.white_right+.15f*rs);
        }}
        /* Never allow the learned black/white span to collapse. */''')
    return source

def retry_candidate(source,variant):
    source=patch_post(source,'post-b')
    # R confirmed grid cup, L position is not confirmed and keep L goal centered.
    source=replace(source,'    if(!strcmp(label,"back_into_goal_column"))back+=15.0;',
                   '    if(c->side==-1 && !strcmp(label,"back_into_goal_column"))back+=15.0;')
    if variant in ('post-g','post-i'):
        # Waveform onset must be beyond the arming gate; small skew can
        # use a shorter retry approach, preserving a larger gap for large skew.
        source=replace(source,'        double back=c->o.enc-centre+44.;','        double back=c->o.enc-centre+(fabs(angle)<RAD(6.)?36.:44.);')
    if variant in ('post-h','post-i'):
        source=replace(source,'        if(!refresh_bias(c)||!move(c,-back,"retry_back")||!refresh_bias(c))return false;',
                       '        if(!move(c,-back,"retry_back")||!refresh_bias(c))return false;')
    return source

def time_candidate(source,variant):
    source=retry_candidate(source,'post-g')
    # Same 30 stationary samples and speed condition; the wheel-speed gate
    # already rejects residual movement. Reduce the redundant fixed wait.
    wait=12 if variant in ('post-j','post-k') else 15
    source=replace(source,'&& k>=30)',f'&& k>={wait})')
    if variant in ('post-j','post-k','post-l'):
        transit={'post-j':60.,'post-k':65.,'post-l':60.}[variant]
        source=replace(source,'||c->pulse[1].state)?24.:55.;',f'||c->pulse[1].state)?24.:{transit:.1f};')
    if variant=='post-l':
        source=replace(source,'#define GRID_SPEED 40.0','#define GRID_SPEED 44.0')
    return source

def crossing_candidate(source,variant):
    source=calibration_candidate(source,'front-p')
    source=replace(source,'                    gap_us = 450000U;','''                    gap_us = 450000U;
                    /* Bound extended first-edge acquisition on L. The
                     * real target edge still must be observed three times. */
                    if(!right_boundary){gap_us=750000U;timeout_us+=400000U;limit_mm+=20.0f;}''')
    if variant in ('front-t','front-u'):
        # Stabilize on the final observed straight before the red marker.
        # A smooth cap reduces false black endpoint drift only in the final
        # segment, rather than slowing the whole course.
        source=replace(source,'            adaptive_black_left=clamp_float(adaptive_black_left,saved_calibration.black_left-.15f*ls,saved_calibration.black_left+0.6f*ls);',
          '''            float cand_final_cap=0.6f;
            if(!right_boundary && ff_anchor_event==8U)
                cand_final_cap-=.45f*clamp_float((odometry.distance_mm-ff_anchor_mm-1180.0f)/200.0f,0.,1.);
            adaptive_black_left=clamp_float(adaptive_black_left,saved_calibration.black_left-.15f*ls,saved_calibration.black_left+cand_final_cap*ls);''')
        source=replace(source,'saved_calibration.black_right+0.6f*rs);','saved_calibration.black_right+cand_final_cap*rs);')
    if variant in ('front-t','front-v'):
        source=replace(source,'        bool recovery_braking = false;','''        if(route_enabled && !right_boundary && ff_anchor_event==8U && !recovery &&
            odometry.distance_mm-ff_anchor_mm>=1380.0f){
            float hi=fmaxf(fabsf((float)left_speed),fabsf((float)right_speed));
            if(hi>155.0f){left_speed=(int32_t)(left_speed*155.0f/hi);right_speed=(int32_t)(right_speed*155.0f/hi);}
        }
        bool recovery_braking = false;''')
    return source

def narrow_candidate(source,variant):
    source=crossing_candidate(source,'front-u')
    if variant in ('front-w','front-x'):
        # After measured event 5, do not force black calibration back to a
        # floor value during line transfer. The final approach cap is retained.
        source=replace(source,'            float cand_final_cap=0.6f;',
                       '            float cand_final_cap=(ff_anchor_event>=5U && ff_anchor_event<8U)?.90f:0.6f;')
    if variant in ('front-x','front-y'):
        # Bounded gap for event7, and longer distance-switch window when
        # the line is being reacquired. The encoder target and edge confirmation
        # remain unchanged. Not an unconditional timed crossing.
        source=replace(source,'                    gap_us=ARC_CROSS7_GAP;','                    gap_us=(!right_boundary?600000U:ARC_CROSS7_GAP);')
        source=replace(source,'now_hrt, odometry.distance_mm, target_mm, ROUTE_DISTANCE_SWITCH_MAX_US);',
                       'now_hrt, odometry.distance_mm, target_mm, (!right_boundary?10000000U:ROUTE_DISTANCE_SWITCH_MAX_US));')
    return source
