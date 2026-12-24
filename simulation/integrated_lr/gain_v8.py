"""Gain scheduling by confirmed route section (host only).
A short blend and dwell prevent kicks. No momentary curvature->gain scaling.
All prior branch/recovery/speed caps remain in force."""
from landmark_v8 import patch_front as landmark_front
VARIANTS=("gain-a","gain-b","gain-c","gain-b-slow","gain-b-handoff","gain-c-handoff","gain-c-fused","gain-c-fused-straight")
def patch_front(s,name):
    assert name in VARIANTS
    s=landmark_front(s,"landmark-adapt-cruise-slow" if name.endswith("slow") else "landmark-adapt-cruise")
    def edit(a,b):
        nonlocal s
        assert s.count(a)==1,(name,a,s.count(a))
        s=s.replace(a,b)
    edit('float derivative_filtered = 0.0f;','float derivative_filtered = 0.0f;\n    int gain_mode=0,gain_pending=0;float gain_time=0,gain_kp=KP,gain_ki=KI,gain_kd=KD;')
    # Reset with the independent cruise controller state; every start, not every sample.
    edit('cruise_cmd=cruise_good=cruise_bad=0;cruise_zone=0;cruise_active=false;',
         'gain_mode=gain_pending=0;gain_time=0;gain_kp=KP;gain_ki=KI;gain_kd=KD;cruise_cmd=cruise_good=cruise_bad=0;cruise_zone=0;cruise_active=false;')
    if name.startswith('gain-a'):
        # Minimal change preset.
        presets=[(1.0,.10,.10),(1.45,.10,.10),(1.55,.10,.10),(1.5,.10,.10)]
    elif name.startswith('gain-b'):
        presets=[(.85,.06,.075),(1.35,.08,.09),(1.50,.075,.10),(1.45,.07,.085)]
    else:
        presets=[(1.0,.075,.08),(1.5,.08,.10),(1.6,.08,.10),(1.5,.07,.09)]
    a=s.index('        const float integral_candidate =')
    b=s.index('        const bool pushes_high =',a)
    gains=',\n                '.join('{'+','.join(f'{v:.3f}f' for v in g)+'}' for g in presets)
    s=s[:a]+'''        /* Segment identity from completed corner/marker and local encoder
           travel. Instantaneous optical error never selects a different gain.
           Difficult section wins on an active crossing; recovery stays as-is. */
        int gain_wanted=2;
        if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){
            float len0=odometry.distance_mm;
            float len1=odometry.distance_mm-first_corner_mm;
            if(!route_corner.turning && ((route_corner.initial_count==0U && len0<1630) ||
                (route_corner.initial_count==1U && first_corner_mm>0 && len1>=130 && len1<820)))gain_wanted=0;
        }else if(route_lap_tracking && route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE)gain_wanted=3;
        else if(route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE || route_seq.state==ROUTE_SEQ_WAIT_FINAL_90)gain_wanted=1;
        else if(route_seq.state==ROUTE_SEQ_DONE && !route_settling && route_cross.status==EDGE_ACQUIRED &&
                feature_anchor.final_seen && odometry.distance_mm-feature_anchor.last_blue_mm<790)gain_wanted=0;
        if(route_cross.status==EDGE_CROSSING || route_settling || route_partial || route_corner.turning)gain_wanted=2;
        if(!route_enabled)gain_wanted=0;
        if(gain_wanted!=gain_pending){gain_pending=gain_wanted;gain_time=0;}
        else gain_time+=dt;
        /* Fast entry into a difficult stage; no chattering on noisy line data. */
        if(gain_mode!=gain_pending && gain_time>=(gain_pending==2?.08f:.25f)){
            gain_mode=gain_pending;
            syslog(LOG_NOTICE,"GAIN_V8 mode=%d mm=%ld state=%u",gain_mode,(long)odometry.distance_mm,(unsigned)route_seq.state);
        }
        static const float gain_table[4][3]={
                PRESETS
        };
        float blend=dt/(.24f+dt),previous_ki=gain_ki;
        gain_kp+=blend*(gain_table[gain_mode][0]-gain_kp);
        gain_ki+=blend*(gain_table[gain_mode][1]-gain_ki);
        gain_kd+=blend*(gain_table[gain_mode][2]-gain_kd);
        /* Bumpless I term and matching active antiwindup/logging. */
        integral=clamp_float(integral*previous_ki/fmaxf(.01f,gain_ki),-I_TERM_LIMIT/gain_ki,I_TERM_LIMIT/gain_ki);
        const float integral_candidate=clamp_float(integral+(error+last_error)*.5f*dt,-I_TERM_LIMIT/gain_ki,I_TERM_LIMIT/gain_ki);
        const float p_term=gain_kp*error;
        const float d_term=gain_kd*derivative_filtered;
        const float candidate_output=p_term+gain_ki*integral_candidate+d_term;

'''.replace('PRESETS',gains)+s[b:]
    edit('const float pid_steering = p_term + KI * integral + d_term;','const float pid_steering = p_term + gain_ki * integral + d_term;')
    edit('motion_state, p_term, KI * integral, d_term, actual_dt_us, recovery,','motion_state, p_term, gain_ki * integral, d_term, actual_dt_us, recovery,')
    edit('(long)(KI * integral * 10.0f)','(long)(gain_ki * integral * 10.0f)')
    if name=="gain-c-fused-straight":
        edit("if(cr<260 || cr>1450)cz=0;","if(cr<260 || cr>1540)cz=0;")
        edit("cz==1?1450.f:cz==2?730.f:600.f","cz==1?1540.f:cz==2?730.f:600.f")
        # Only the first straight has the extra speed headroom. Later sections unchanged.
        edit("target=fminf(165.f+(245.0f-165.f)*ramp, fminf(245.0f,285.f*mean/fmaxf(1,hi)));",
             "float cruise_cap=cz==1?260.f:245.f;target=fminf(165.f+(cruise_cap-165.f)*ramp,fminf(cruise_cap,285.f*mean/fmaxf(1,hi)));")
    return s
