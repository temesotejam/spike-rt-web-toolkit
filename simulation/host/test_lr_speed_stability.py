"""L/R adaptive crossing and curvature-preserving speed trials.
Uses unchanged strict host checker. Only experimental source copies.
"""
import test_segment_speed as segment
d=segment.disturbance
base=segment.base
prev=base.patched
PARENT='segment140_strict'
# First crossing: increase prompt steering while line is visible; later
# crossing bias is separate and remains bounded by existing steering cap.
CROSS={
 'c1_45':(45,35,0),'c1_55':(55,35,0),'c1_65':(65,35,0),
 'c5_45':(35,45,0),'c5_55':(35,55,0),
 'c1_55_c5_45':(55,45,0),'c1_55_c5_55':(55,55,0),
 'early80':(35,35,80),'early85':(35,35,85),'early88':(35,35,88),
 'early85_c5_45':(35,45,85),
}
for k in CROSS:base.CONFIGS[k]=base.CONFIGS[PARENT]
SPEED={
 'arc118':(PARENT,.18,0),'arc130':(PARENT,.30,0),'arc145':(PARENT,.45,0),
 'arc118_all':(PARENT,.18,1),'arc130_all':(PARENT,.30,1),'arc145_all':(PARENT,.45,1),
 'wide_arc118':('wide1900_1100',.18,1),'wide_arc130':('wide1900_1100',.30,1),
 'wide_arc130_inner':('wide1900_1100',.30,0),
 'wide_arc145':('wide1900_1100',.45,1),
 'wide_arc130_guard':('wide1900_1100',.30,0),
 'wide_arc145_guard':('wide1900_1100',.45,1),
 'lr_wide_rarc_guard':('wide1900_1100',.30,0),
 'lr_wide_rarc118_guard':('wide1900_1100',.18,1),
 'lr_wide_rarc_t6_guard':('wide_t6_230',.30,0),
}
for k in SPEED:base.CONFIGS[k]=base.CONFIGS[PARENT]
STRAIGHT={
 'str180_405':(180,405,160),'str220_405':(220,405,200),
 'str180_450':(180,450,180),'str220_450':(220,450,200),
 'str220_480':(220,480,200),
}
for k in STRAIGHT:base.CONFIGS[k]=base.CONFIGS[PARENT]
# Broader conservative straight windows; bounds are offline geometry-based
# and remain relative to run start or physically recognized first corner.
WIDE={
 'wide1750_1000':('str220_405',1750,1000),
 'wide1900_1100':('str220_405',1900,1100),
 'wide2000_1150':('str220_405',2000,1150),
 'wide1750_1000_450':('str220_450',1750,1000),
 'wide1900_1100_450':('str220_450',1900,1100),
}
for k in WIDE:base.CONFIGS[k]=base.CONFIGS[PARENT]
LATE6={
 'wide_c6_45':('wide1900_1100',45,400000),
 'wide_c6_55':('wide1900_1100',55,400000),
 'wide_c6_65':('wide1900_1100',65,400000),
 'wide_c6_55_early':('wide1900_1100',55,200000),
 'wide_c6_55_late':('wide1900_1100',55,700000),
}
for k in LATE6:base.CONFIGS[k]=base.CONFIGS[PARENT]
T6={
 'wide_t6_200':(200,False),'wide_t6_210':(210,False),
 'wide_t6_230':(230,False),'wide_t6_240':(240,False),
 'wide_t6_anchor180':(180,True),'wide_t6_anchor190':(190,True),
 'wide_t6_anchor200':(200,True),
}
for k in T6:base.CONFIGS[k]=base.CONFIGS[PARENT]
UNCERTAINTY={
 'lr_rarc_odo12':('lr_wide_rarc_guard',1.2,12.0),
 'lr_rarc_odo16':('lr_wide_rarc_guard',1.6,16.0),
 'lr_rarc_odo20':('lr_wide_rarc_guard',2.0,20.0),
 'lr_t6_rarc_odo16':('lr_wide_rarc_t6_guard',1.6,16.0),
 'lr_r_only_odo16':('lr_wide_rarc_guard',1.6,16.0),
 'lr_r_only_odo16_l75':('lr_wide_rarc_guard',1.6,16.0),
 'lr_r_only_odo16_l80':('lr_wide_rarc_guard',1.6,16.0),
}
for k in UNCERTAINTY:base.CONFIGS[k]=base.CONFIGS[PARENT]
def patch(src,config):
    if config in UNCERTAINTY:
        parent,rate,yaw=UNCERTAINTY[config]
        src=patch(src,parent)
        src=base.change(src,'    bool segment_launch_uncertain=false;',
            '    bool segment_launch_uncertain=false;\n    float speed_yaw_residual=0;unsigned speed_uncertain_ticks=0;')
        src=base.change(src,'segment_launch_uncertain=false;dist_near_ticks=0;dist_extra=0.0f;',
            'segment_launch_uncertain=false;dist_near_ticks=0;dist_extra=0.0f;speed_yaw_residual=0;speed_uncertain_ticks=0;')
        if config.endswith('_l75') or config.endswith('_l80'):
            contrast=75 if config.endswith('_l75') else 80
            src=base.change(src,'normalized_left-normalized_right)<50.0f)',
                f'normalized_left-normalized_right)<(right_boundary?50.0f:{contrast}.0f))')
        return base.change(src,'            route_heading_update(&route_heading,route_yaw,route_yaw_rate,',
            f'''            /* Persistent gyro/encoder disagreement is observable,
             * absolute true pose is not. Revert the extra acceleration
             * for this run when the two sources disagree substantially. */
            if(gyro_valid && ({0 if config.startswith('lr_r_only_odo16') else 1} || right_boundary)){{
                speed_yaw_residual+=dt/(0.25f+dt)*(gyro_rate-route_yaw_rate-speed_yaw_residual);
                if(fabsf(speed_yaw_residual)>{rate:.1f}f ||
                   fabsf(remainderf(gyro_yaw-route_yaw,360.0f))>{yaw:.1f}f){{
                    if(speed_uncertain_ticks<40U)++speed_uncertain_ticks;
                }}else speed_uncertain_ticks=0U;
                if(speed_uncertain_ticks>=40U)segment_launch_uncertain=true;
            }}else speed_uncertain_ticks=0U;
            route_heading_update(&route_heading,route_yaw,route_yaw_rate,''')
    if config in CROSS:
        c1,c5,early=CROSS[config]
        src=prev(src,PARENT)
        if c1!=35:
            src=base.change(src,'                    cross_bias = LR_CROSS1_BIAS;',
                f'                    cross_bias = !right_boundary?{c1}.0f:LR_CROSS1_BIAS;')
            src=base.change(src,'                        cross_bias = LR_CROSS1_LATE_BIAS;',
                f'                        cross_bias = !right_boundary?fmaxf({c1}.0f,LR_CROSS1_LATE_BIAS):LR_CROSS1_LATE_BIAS;')
        if c5!=35:
            src=base.change(src,'                if (visible && !recovery) {\n                    const bool source_edge',
                f'                if(!right_boundary && crossing_event==5U)cross_bias={c5}.0f;\n                if (visible && !recovery) {{\n                    const bool source_edge')
        if early:
            anchor='                if (corners_before == 0U && route_corner.initial_count == 1U)'
            src=base.change(src,anchor,f'''                /* L second corner: when a real source edge is visible,
                 * allow anticipatory crossing while still completing the turn.
                 * No blind or coordinate-triggered retarget. */
                if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==1U && route_corner.turning &&
                   route_corner.continuous_deg-route_corner.reference_deg>={early}.0f &&
                   route_corner.continuous_deg-route_corner.reference_deg<=105.0f &&
                   route_yaw_rate>0.0f && !blue_left && !blue_right &&
                   correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)){{
                    ++route_corner.initial_count;route_corner.turning=false;route_corner.stable_ticks=0;
                    corner.second_90_complete=true;
                }}
'''+anchor)
        return src
    if config in T6:
        mm,anchor=T6[config]
        src=patch(src,'wide1900_1100')
        src=base.change(src,'const float target_mm = route_seq.state == ROUTE_SEQ_WAIT_T6 ? ROUTE_T6_DIST_MM : ROUTE_T7_DIST_MM;',
         f'const float target_mm = route_seq.state == ROUTE_SEQ_WAIT_T6 ? (right_boundary?ROUTE_T6_DIST_MM:{mm}.0f) : ROUTE_T7_DIST_MM;')
        if anchor:
            src=base.change(src,'                    active_right_boundary = route_cross.target_right;',
                '''                    /* Anchor the next distance gate to the confirmed
                     * physical edge; preserve its original timeout. */
                    if(!right_boundary && crossing_event==5U && route_distance_switch.valid)
                        route_distance_switch.start_mm=odometry.distance_mm;
                    active_right_boundary = route_cross.target_right;''')
        return src
    if config in LATE6:
        parent,bias,after=LATE6[config]
        src=patch(src,parent)
        anchor='                    if (source_edge && crossing_event == 2U && elapsed >= LR_CROSS2_LATE_US)\n                        cross_bias = LR_CROSS2_LATE_BIAS;'
        return base.change(src,anchor,anchor+f'''
                    /* Event 6: prompt a stronger crossing only if the old
                     * edge is still directly observed. No extended timeout,
                     * no blind advance or relaxed target-edge confirmation. */
                    if(!right_boundary && crossing_event==6U && source_edge && elapsed>={after}U)
                        cross_bias={bias}.0f;''')
    if config in WIDE:
        parent,first,bottom=WIDE[config]
        src=patch(src,parent)
        src=base.change(src,'(1350.0f-odometry.distance_mm)/250.0f',f'({first}.0f-odometry.distance_mm)/350.0f')
        return base.change(src,'(650.0f-(odometry.distance_mm-first_corner_mm))/180.0f',
            f'({bottom}.0f-(odometry.distance_mm-first_corner_mm))/300.0f')
    if config in STRAIGHT:
        extra,cap,ramp=STRAIGHT[config]
        src=prev(src,PARENT)
        src=base.change(src,'140.0f*segment_factor*',f'{extra}.0f*segment_factor*')
        src=base.change(src,'dist_extra+160.0f*dt','dist_extra+'+str(ramp)+'.0f*dt')
        return base.change(src,'int32_t headroom=405-','int32_t headroom='+str(cap)+'-')
    if config not in SPEED:return prev(src,config)
    parent,gain,scope=SPEED[config]
    src=patch(src,parent)
    src=base.change(src,'    unsigned dist_near_ticks=0;',
        '    unsigned arc_speed_ready=0;float arc_speed_ratio=0;\n    unsigned dist_near_ticks=0;')
    src=base.change(src,'                run_start_hrt = now_hrt;',
        '                run_start_hrt = now_hrt;\n                arc_speed_ready=0;arc_speed_ratio=0;')
    anchor='\n#endif\n\n        bool recovery_braking'
    return base.change(src,anchor,f'''
        /* Curvature-preserving speed boost: use observable expected edge
         * contrast (including partial high-contrast samples), not map pose.
         * Scaling both commands maintains commanded wheel-speed ratio.
         * Existing line uncertainty, crossing and recovery caps dominate. */
        const bool arc_sector=route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE ||
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
            ({int(scope==1)} && route_seq.state==ROUTE_SEQ_WAIT_FINAL_90);
        float speed_contrast=active_right_boundary?normalized_right-normalized_left:
            normalized_left-normalized_right;
        bool arc_speed_ok=route_enabled && arc_sector && ({0 if config.endswith("_guard") else 1} || !segment_launch_uncertain) && ({0 if config.startswith("lr_wide_rarc") else 1} || right_boundary) && speed_contrast>=35.0f &&
            route_cross.status==EDGE_ACQUIRED && !route_settling && !route_partial &&
            !recovery && recovery_resume_hrt==0U && !opposite && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && !blue_left && !blue_right &&
            !blue_assist_active && !blue_junction_override &&
            fabsf(odometry.curvature_per_m)<8.0f && abs_error<28.0f &&
            fabsf(derivative_filtered)<350.0f && left_speed>0 && right_speed>0;
        if(arc_speed_ok){{if(arc_speed_ready<30U)++arc_speed_ready;}}
        else arc_speed_ready=0;
        float want_arc=arc_speed_ready>=30U?{gain:.3f}f*
            clamp_float((28.0f-abs_error)/12.0f,0,1):0;
        arc_speed_ratio=fminf(want_arc,arc_speed_ratio+0.8f*dt);
        float hi_arc=(float)(left_speed>right_speed?left_speed:right_speed);
        float ratio_arc=fminf(1.0f+arc_speed_ratio,(float)MAX_WHEEL_SPEED/fmaxf(hi_arc,1));
        if(ratio_arc>1.0f){{
            left_speed=(int32_t)(left_speed*ratio_arc+0.5f);
            right_speed=(int32_t)(right_speed*ratio_arc+0.5f);
        }}
#endif

        bool recovery_braking''')
base.patched=patch

def main():
    import sys
    if '--nominal' in sys.argv:
        sys.argv.remove('--nominal')
        nominal_cases=d.case_list
        d.case_list=lambda mode:[x for x in nominal_cases('tune') if x[0]=='nominal']
    if '--focus' in sys.argv:
        sys.argv.remove('--focus')
        case_list=d.case_list
        def focus(mode):
            v=[x for x in case_list('subtle') if x[0] in ('subtle1_2','subtle5_4','subtle0_0','subtle2_3','subtle4_1')]
            for label,a,h,f,p,extra in d.start.cases('mixed_verify'):
                if label in ('mixed3_0','mixed0_1','mixed5_3'):
                    v.append((label,p,{**extra,'HOST_START_LATERAL_MM':str(a),'HOST_START_HEADING_DEG':str(h),'HOST_START_FORWARD_MM':str(f)}))
            return [('nominal',d.sens.DEFAULT,{})]+v
        d.case_list=focus
    if '--latefocus' in sys.argv:
        sys.argv.remove('--latefocus')
        prior_cases=d.case_list
        d.case_list=lambda mode:[x for x in prior_cases('subtle') if x[0] in ('subtle0_0','subtle0_1','subtle1_2','subtle5_4')]+[x for x in prior_cases('tune') if x[0] in ('nominal','wheel_skew','compound1','compound2')]
    if '--fresh' in sys.argv:
        sys.argv.remove('--fresh')
        def fresh(mode):
            rows=[]
            for i,p in enumerate(d.sens.PROFILES):
                for j,(lat,heading,forward) in enumerate([(-6,4,-4),(6,-4,0),(-3,-2,0),(3,2,-3)]):
                    k=(i+j)%4
                    off=(1.5,-2.5,3.0,-1.0)[j];gain=(-.025,.035,.015,-.045)[j]
                    wl,wr=((.9955,1.0045),(1.0045,.9955),(.99,1.01),(1.01,.99))[k]
                    e={**d.light(off,gain,(.4,-.5,.6,-.4)[j],(.4,-.4,0,.5)[j],1,.7,
                       t=11+5*j,duration=78+3*j,ramp=1.1+.2*i,seed=1493+19*i+j),
                       **d.wheel(wl,wr,(1,1,.99,1.01)[k],(.15,-.15,.3,-.3)[k]),
                       'HOST_START_LATERAL_MM':str(lat),'HOST_START_HEADING_DEG':str(heading),
                       'HOST_START_FORWARD_MM':str(forward),
                       'HOST_SENSOR_CENTER_SPACING_MM':str((23,24,25)[(i+j)%3]),
                       'HOST_SENSOR_FORWARD_MM':str((33,35,37)[(i+2*j)%3]),
                       'HOST_OPTICAL_SIGMA_MM':str((3.1,3.5,4.0)[(i+j)%3]),
                       'HOST_MOTOR_TAU':str((.101,.111,.121)[(i+2*j)%3])}
                    rows.append((f'fresh_combo{i}_{j}',p,e))
            return rows
        # disturbance.main supplies the corrected R center, but extra
        # overrides it; fresh offsets are relative to the selected route.
        # Handle both routes with start.main by wrapping its case generator.
        def fresh_start(mode):
            rows=[]
            for label,p,e in fresh(mode):
                e=e.copy()
                a=float(e.pop('HOST_START_LATERAL_MM'));h=float(e.pop('HOST_START_HEADING_DEG'));f=float(e.pop('HOST_START_FORWARD_MM'))
                rows.append((label,a,h,f,p,e))
            return rows
        d.start.cases=fresh_start
        d.start.main()
        return
    if '--start' in sys.argv:
        sys.argv.remove('--start');d.start.main()
    else:d.main()
if __name__=='__main__':main()
