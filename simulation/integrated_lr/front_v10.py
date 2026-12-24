"""V10 experimental dynamics candidates, based on exact V9 firmware. No deployed changes."""
VARIANTS=('v10-turn','v10-smooth','v10-smooth-fast','v10-corridor','v10-corridor-fast','v10-corridor-guard','v10-corridor-guardfast','v10-edge','v10-edge-fast','v10-edge-align','v10-edge-align-soft')
def patch(source,variant):
    assert variant in VARIANTS
    def e(a,b):
        nonlocal source
        assert source.count(a)==1,(variant,a,source.count(a))
        source=source.replace(a,b)
    # Verify the end of a false turn: no event/count change and no yaw snap.
    e('unsigned cand_corner_ticks=0;', 'unsigned cand_corner_ticks=0; float quiet_corner_s=0;')
    a='                if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&'
    e(a,'''                /* A short correction is not a completed corner. A false
                 * turning latch suppresses straight cruise for the rest of the
                 * straight. Release only on sustained observed straight,
                 * low yaw change, and no changes to the corner count/ref. */
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.turning &&
                   route_corner.initial_count<2 && fabsf(route_corner.continuous_deg-route_corner.reference_deg)<30 &&
                   fabsf(route_yaw_rate)<4 && fabsf(odometry.curvature_per_m)<.6f &&
                   !blue_left && !blue_right && correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    quiet_corner_s+=dt;
                    if(quiet_corner_s>=.45f){route_corner.turning=false;route_corner.stable_ticks=0;quiet_corner_s=0;}
                }else quiet_corner_s=0;
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&''')
    # Bound extra guidance to the first two nominal turn approaches, and avoid
    # interpreting shallow straight correction as a loss-on-curve.
    e('        if(route_enabled && !recovery && left_speed>0 && right_speed>0 &&\n           (route_cross.status==EDGE_CROSSING', '''        if(route_enabled && !recovery && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
             route_corner.initial_count<2 && left_speed>0 && right_speed>0){
            float d=route_corner.initial_count==0?odometry.distance_mm:odometry.distance_mm-first_corner_mm;
            float approach=route_corner.initial_count==0?1850.f:900.f;
            float ratio=clamp_float((d-approach)/220.f,0,1);
            float cap=185.f-30.f*ratio;
            if(route_corner.turning && fabsf(route_heading.rate_dps)>6.f)cap=fminf(cap,155.f);
            float hi=fmaxf(left_speed,right_speed);
            if(hi>cap){left_speed=(int32_t)(left_speed*cap/hi+.5f);right_speed=(int32_t)(right_speed*cap/hi+.5f);}
        }
        if(route_enabled && !recovery && left_speed>0 && right_speed>0 &&
           (route_cross.status==EDGE_CROSSING''')
    # Do not change loss timeout/confirmed route transitions.
    if variant in ('v10-corridor','v10-corridor-fast','v10-corridor-guard','v10-corridor-guardfast'):
        e('float cruise_cmd=0,cruise_good=0,cruise_bad=0;', 'float corridor_heading=0,corridor_rate=0,corridor_diff=0; bool corridor_latched=false; float cruise_cmd=0,cruise_good=0,cruise_bad=0;')
        e('''        bool hard=route_enabled && cz && !recovery && recovery_resume_hrt==0 &&''', '''        /* Single-line straight corridor: allow either sensor to see black;
           no centring correction while there is a substantial dark shoulder.
           Keep a relative heading reference and gently steer only at the
           edge of coverage. No authority outside qualified straight zones. */
        bool hard=route_enabled && cz && !recovery && recovery_resume_hrt==0 &&''')
        e('''            fabsf(route_heading.rate_dps)<21 && fabsf(steering)<65;''', '''            fabsf(route_heading.rate_dps)<25;''')
        e('''        bool stable=hard && center_min<71 && fabsf(route_heading.rate_dps)<11 &&
            fabsf(steering)<40 && (width_seen||matched);''', '''        bool stable=hard && center_min<65 && fabsf(route_heading.rate_dps)<11 && (width_seen||matched||opposite);''')
        e('''            cruise_good=cruise_bad=0;cruise_active=false;cruise_zone=cz;''', '''            cruise_good=cruise_bad=0;cruise_active=false;cruise_zone=cz;corridor_latched=false;''')
        e('''                float ratio=cruise_cmd/fmaxf(1,mean);
                ratio=fminf(ratio,285.f/fmaxf(1,hi));
                left_speed=(int32_t)(left_speed*ratio+.5f);
                right_speed=(int32_t)(right_speed*ratio+.5f);''', '''                if(!corridor_latched){
                    corridor_heading=route_heading.yaw_deg;
                    corridor_rate=route_heading.rate_dps;
                    corridor_diff=.5f*(left_speed-right_speed);
                    corridor_latched=true;
                }
                corridor_rate+=dt/(.12f+dt)*(route_heading.rate_dps-corridor_rate);
                float side=normalized_left-normalized_right;
                /* Black/white edge is allowed. Correction rises only as
                   the darker reading becomes a weak gray shoulder. */
                float shoulder=clamp_float((center_min-42.f)/35.f,0,1);
                float optical=30.f*shoulder*clamp_float(side/18.f,-1.f,1.f);
                float delta=remainderf(route_heading.yaw_deg-corridor_heading,360.f);
                float hold=clamp_float(2.6f*delta+.85f*corridor_rate,-20.f,20.f);
                if(shoulder>.3f && fabsf(side)>14.f){
                    /* Shift heading reference slowly toward recovering edge. */
                    corridor_heading-=clamp_float(optical*.08f,-2.f,2.f)*dt;
                }
                float demand=clamp_float(optical+hold,-45.f,45.f);
                corridor_diff+=clamp_float(dt/(.07f+dt)*(demand-corridor_diff),-420.f*dt,420.f*dt);
                float common=fminf(cruise_cmd,285.f-fabsf(corridor_diff));
                left_speed=(int32_t)(common+corridor_diff+.5f);
                right_speed=(int32_t)(common-corridor_diff+.5f);''')
        e('''                cruise_cmd=.5f*(left_speed+right_speed);
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;}''', '''                cruise_cmd=.5f*(left_speed+right_speed);corridor_latched=false;
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;corridor_latched=false;}''')
        if variant in ('v10-corridor-guard','v10-corridor-guardfast'):
            e('float demand=clamp_float(optical+hold,-45.f,45.f);', '''/* Only relax feedback inside a strongly visible corridor.
                   Fade back into the existing optical controller before losing
                   the dark shoulder, or if departure heading is large. */
                float confidence=clamp_float((58.f-center_min)/34.f,0,1);
                confidence*=clamp_float((8.f-fabsf(delta))/4.f,0,1);
                float raw_diff=.5f*(left_speed-right_speed);
                float demand=clamp_float(confidence*(optical+hold)+(1.f-confidence)*raw_diff,-65.f,65.f);''')
        if variant in ('v10-corridor-fast','v10-corridor-guardfast'):
            e('if(cr<260 || cr>1450)cz=0;', 'if(cr<260 || cr>1650)cz=0;')
            e('float edge_cap=cz==1?1450.f:cz==2?730.f:600.f;', 'float edge_cap=cz==1?1650.f:cz==2?730.f:600.f;')
            e('165.f+(245.0f-165.f)*ramp, fminf(245.0f,', '165.f+(260.0f-165.f)*ramp, fminf(260.0f,')
        return source
    if variant=='v10-turn':return source
    e('float cruise_cmd=0,cruise_good=0,cruise_bad=0;', 'float smooth_diff=0; bool smooth_valid=false; float cruise_cmd=0,cruise_good=0,cruise_bad=0;')
    e('        const float filter_alpha =\n            dt / (DERIVATIVE_FILTER_TAU_S + dt);','''        float deriv_tau=width_window>.35f && !route_corner.turning && !recovery?.065f:DERIVATIVE_FILTER_TAU_S;
        const float filter_alpha = dt/(deriv_tau+dt);''')
    e('{1.000f,0.075f,0.080f}', '{0.850f,0.055f,0.055f}')
    e('float target=mean;\n            if(cruise_active && hard)', 'float target=mean;\n            if(cruise_active && hard)')
    # The existing code multiplies wheel commands when raising common mode.
    # Use a bounded smoothed wheel difference instead, only on trusted straight.
    e('''                float ratio=cruise_cmd/fmaxf(1,mean);
                ratio=fminf(ratio,285.f/fmaxf(1,hi));
                left_speed=(int32_t)(left_speed*ratio+.5f);
                right_speed=(int32_t)(right_speed*ratio+.5f);''','''                float diff=clamp_float(.5f*(left_speed-right_speed),-55.f,55.f);
                if(!smooth_valid){smooth_diff=diff;smooth_valid=true;}
                float dest=smooth_diff+dt/(.065f+dt)*(diff-smooth_diff);
                smooth_diff+=clamp_float(dest-smooth_diff,-380.f*dt,380.f*dt);
                float common=fminf(cruise_cmd,285.f-fabsf(smooth_diff));
                left_speed=(int32_t)(common+smooth_diff+.5f);
                right_speed=(int32_t)(common-smooth_diff+.5f);''')
    e('''                cruise_cmd=.5f*(left_speed+right_speed);
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;}''','''                cruise_cmd=.5f*(left_speed+right_speed);smooth_valid=false;
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;smooth_valid=false;}''')
    if variant in ('v10-edge','v10-edge-fast','v10-edge-align','v10-edge-align-soft'):
        e('error=(1-width_window)*error+width_window*width_error;', '''/* Preserve the selected edge; accept a finite optical corridor.
             Opposite sensor observations retain full correction. */
            float mix=0.0f;
            error=(1-mix)*error+mix*width_error;
            if(matched && !opposite){
                float tolerance=7.f*width_window;
                error=copysignf(fmaxf(0.f,fabsf(error)-tolerance),error);
            }''')
        # Avoid extra strict derivative and integral reaction around edge target.
        # The fixed front turn caps and all loss/branch guards remain.
    if variant in ('v10-edge-align','v10-edge-align-soft'):
        # The final red handoff is particularly sensitive to lateral pose;
        # preserve V9 final approach, and relax only initial/middle straight.
        e('float mix=0.0f;', 'float mix=route_seq.state==ROUTE_SEQ_DONE?width_window:0.0f;')
        e('float tolerance=7.f*width_window;', 'float tolerance=route_seq.state==ROUTE_SEQ_DONE?0.f:7.f*width_window;')
        e('float deriv_tau=width_window>.35f && !route_corner.turning && !recovery?', 'float deriv_tau=width_window>.35f && route_seq.state!=ROUTE_SEQ_DONE && !route_corner.turning && !recovery?')
        e('gain_kp+=blend*(gain_table[gain_mode][0]-gain_kp);', 'gain_kp+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?1.f:gain_table[gain_mode][0])-gain_kp);')
        e('gain_ki+=blend*(gain_table[gain_mode][1]-gain_ki);', 'gain_ki+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?.075f:gain_table[gain_mode][1])-gain_ki);')
        e('gain_kd+=blend*(gain_table[gain_mode][2]-gain_kd);', 'gain_kd+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?.080f:gain_table[gain_mode][2])-gain_kd);')
        e('''                float diff=clamp_float(.5f*(left_speed-right_speed),-55.f,55.f);''','''                if(cz==3){
                    float ratio=cruise_cmd/fmaxf(1,mean);
                    ratio=fminf(ratio,285.f/fmaxf(1,hi));
                    left_speed=(int32_t)(left_speed*ratio+.5f);
                    right_speed=(int32_t)(right_speed*ratio+.5f);
                    smooth_valid=false;
                }else{
                float diff=clamp_float(.5f*(left_speed-right_speed),-55.f,55.f);''')
        e('right_speed=(int32_t)(common-smooth_diff+.5f);','right_speed=(int32_t)(common-smooth_diff+.5f);}')
        if variant=='v10-edge-align-soft':
            e('7.f*width_window;', '4.f*width_window;')
    if variant in ('v10-smooth-fast','v10-edge-fast'):
        e('if(cr<260 || cr>1450)cz=0;', 'if(cr<260 || cr>1650)cz=0;')
        e('float edge_cap=cz==1?1450.f:cz==2?730.f:600.f;', 'float edge_cap=cz==1?1650.f:cz==2?730.f:600.f;')
        e('165.f+(245.0f-165.f)*ramp, fminf(245.0f,', '165.f+(255.0f-165.f)*ramp, fminf(255.0f,')
    return source
