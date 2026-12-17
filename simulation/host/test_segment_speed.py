"""Segment-aware speed envelope candidate; strict L/R A/B (host only).
Only local sensor evidence and landmark-relative encoder distances affect commands.
The existing route order, crossing, recovery and goal logic is unchanged.
"""
import test_disturbance_robustness as disturbance
base=disturbance.base
previous_patch=base.patched

# (parent, maximum supplementary common-mode speed, extra final window, cap)
# Keep steering authority unchanged; don't add speed in turns, crossing,
# branch ambiguity or recovery. Endpoint taper is an additional braking margin.
SCHEDULES={
    'segment60':('ref_temporal_safe',60,True,405),
    'segment100':('ref_temporal_safe',100,True,405),
    'segment140':('ref_temporal_safe',140,True,405),
    'segment140_guarded':('ref_temporal_safe',140,True,405),
    'segment140_checked':('ref_temporal_safe',140,True,405),
    'segment140_strict':('ref_temporal_safe',140,True,405),
    'anchor_segment100':('shared_anchor',100,True,405),
    'segment100_no_blue':('ref_temporal_safe',100,False,405),
}
for k,(parent,*_) in SCHEDULES.items():
    base.CONFIGS[k]=base.CONFIGS[parent]

# Scale both wheel commands together to retain commanded curvature. Only
# confirmed black edge, no turns in route-crossing state; a separate test
# from straight boost because higher velocity changes feedback latency.
ARC_SCHEDULES={
    'arc10':('ref_temporal_safe',.10),
    'arc20':('ref_temporal_safe',.20),
    'arc30':('ref_temporal_safe',.30),
    'anchor_arc10':('shared_anchor',.10),
    'anchor_arc20':('shared_anchor',.20),
    'anchor_arc30':('shared_anchor',.30),
}
for k,(parent,_) in ARC_SCHEDULES.items():base.CONFIGS[k]=base.CONFIGS[parent]

CROSS_SCHEDULES={
    'cross75':('shared_anchor',75),
    'cross80':('shared_anchor',80),
    'cross90':('shared_anchor',90),
    'cross75_ref':('ref_temporal_safe',75),
    'cross80_ref':('ref_temporal_safe',80),
}
for k,(parent,_) in CROSS_SCHEDULES.items():base.CONFIGS[k]=base.CONFIGS[parent]

def patch(src,config):
    if config in CROSS_SCHEDULES:
        parent,cap=CROSS_SCHEDULES[config]
        src=previous_patch(src,parent)
        old="""        if (route_enabled && route_cross.status == EDGE_CROSSING &&
            base_speed > ROUTE_CROSS_BASE_CAP_DPS) {
            base_speed = ROUTE_CROSS_BASE_CAP_DPS;
        }"""
        return base.change(src,old,f'''        /* Critical crossings use a separate speed cap. Existing steering,
         * timeout, physical-travel checks and reacquisition are untouched. */
        if (route_enabled && route_cross.status == EDGE_CROSSING) {{
            int32_t cross_cap=(crossing_event==1U || crossing_event==7U)?
                  {cap}:ROUTE_CROSS_BASE_CAP_DPS;
            if(base_speed>cross_cap)base_speed=cross_cap;
        }}''')
    if config in ARC_SCHEDULES:
        parent,scale=ARC_SCHEDULES[config]
        src=previous_patch(src,parent)
        src=base.change(src,'    unsigned dist_near_ticks=0;',
            '    unsigned arc_speed_ticks=0;\n    float arc_speed_gain=0;\n    unsigned dist_near_ticks=0;')
        src=base.change(src,'                run_start_hrt = now_hrt;',
            '                run_start_hrt = now_hrt;\n                arc_speed_ticks=0;arc_speed_gain=0;')
        return base.change(src,'        left_speed+=spatial_add;right_speed+=spatial_add;',f'''        left_speed+=spatial_add;right_speed+=spatial_add;
        /* Scale v and yaw commands together, not common mode alone.
         * Only in confirmed arc tracking; crossing and blue gates win. */
        const bool arc_sector=route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE ||
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
            route_seq.state==ROUTE_SEQ_WAIT_FINAL_90;
        const bool arc_speed_ok=route_enabled && arc_sector && matched &&
            route_cross.status==EDGE_ACQUIRED && !route_settling && !route_partial &&
            !recovery && recovery_resume_hrt==0U && !opposite && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && !blue_left && !blue_right &&
            !blue_assist_active && !blue_junction_override &&
            fabsf(odometry.curvature_per_m)>0.6f && fabsf(odometry.curvature_per_m)<6.0f &&
            abs_error<16.0f && fabsf(derivative_filtered)<180.0f &&
            left_speed>0 && right_speed>0;
        if(arc_speed_ok){{if(arc_speed_ticks<60U)++arc_speed_ticks;}}
        else arc_speed_ticks=0U;
        float demand=arc_speed_ticks>=60U?{scale:.3f}f*
            clamp_float((16.0f-abs_error)/8.0f,0,1):0.0f;
        arc_speed_gain=fminf(demand,arc_speed_gain+0.5f*dt);
        float hi=(float)(left_speed>right_speed?left_speed:right_speed);
        float ratio=fminf(1.0f+arc_speed_gain,(float)MAX_WHEEL_SPEED/fmaxf(hi,1));
        if(ratio>1.0f){{
            left_speed=(int32_t)(ratio*left_speed+0.5f);
            right_speed=(int32_t)(ratio*right_speed+0.5f);
        }}''')

    if config not in SCHEDULES:return previous_patch(src,config)
    parent,extra,final,cap=SCHEDULES[config]
    src=previous_patch(src,parent)
    if config in ('segment140_guarded','segment140_checked','segment140_strict'):
        src=base.change(src,'    unsigned dist_near_ticks=0;',
            '    bool segment_launch_uncertain=false;\n    unsigned dist_near_ticks=0;')
        src=base.change(src,'                run_start_hrt = now_hrt;',
            '                run_start_hrt = now_hrt;\n                segment_launch_uncertain=false;dist_near_ticks=0;dist_extra=0.0f;')
    begin=src.index('        bool dist_window=false;')
    end=src.index('        bool recovery_braking',begin)
    old=src[begin:end]
    tail='\n#endif\n\n' if '#endif' in old else '\n\n'
    assert 'int32_t spatial_add=' in old and old.count('left_speed+=spatial_add;right_speed+=spatial_add;')==1
    replacement=f'''        /* Supplementary common-mode speed schedule. Reanchor distances to
         * observed corners/blue landmarks. Taper to zero well before the
         * next turn, including margin for accumulated distance error.
         * No speed bonus while crossing or relying on dead reckoning alone. */
        float segment_factor=0.0f;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){{
            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f)
                segment_factor=clamp_float((1350.0f-odometry.distance_mm)/250.0f,0,1);
            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>=280.0f)
                segment_factor=clamp_float((650.0f-(odometry.distance_mm-first_corner_mm))/180.0f,0,1);
        }}
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>=500.0f)
            segment_factor=clamp_float((800.0f-(odometry.distance_mm-final_corner_mm))/180.0f,0,1);
        if({int(final)} && route_enabled && route_seq.state==ROUTE_SEQ_DONE &&
           lr_final_blue_seen && odometry.distance_mm-lr_last_blue_mm>=150.0f)
            segment_factor=fmaxf(segment_factor,clamp_float((520.0f-(odometry.distance_mm-lr_last_blue_mm))/180.0f,0,1));
        bool dist_speed_ok=dist_gate && spatial.near_edge && matched && segment_factor>0.0f &&
            !recovery && recovery_resume_hrt==0U && base_speed>=150 &&
            abs_error<12.0f && fabsf(steering)<30.0f &&
            fabsf(derivative_filtered)<200.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<10.0f &&
            fabsf(route_heading.rate_dps)<12.0f;
        if(dist_speed_ok){{if(dist_near_ticks<40U)++dist_near_ticks;}}
        else dist_near_ticks=0U;
        float segment_demand=dist_near_ticks>=40U?
             {extra}.0f*segment_factor*clamp_float((12.0f-abs_error)/6.0f,0,1):0.0f;
        dist_extra=fminf(segment_demand,dist_extra+160.0f*dt);
        int32_t spatial_add=(int32_t)(dist_extra+0.5f);
        int32_t headroom={cap}-(left_speed>right_speed?left_speed:right_speed);
        spatial_add=clamp_int32(spatial_add,0,headroom>0?headroom:0);
        if(spatial_add>0)++dist_boost;
        left_speed+=spatial_add;right_speed+=spatial_add;'''
    if config in ('segment140_guarded','segment140_checked','segment140_strict'):
        # Retain previous exact speed path if launch has required recovery.
        # The latch is evaluated before supplementary acceleration can start.
        fallback=old.split('#endif',1)[0].rstrip()
        replacement='''        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
           route_corner.initial_count==0U && odometry.distance_mm<280.0f && recovery)
            segment_launch_uncertain=true;
        if(SEG_CHECK && now_hrt-run_start_hrt<=100000U &&
           (active_right_boundary?normalized_right-normalized_left:
               normalized_left-normalized_right)<SEG_CONTRAST)
            segment_launch_uncertain=true;
        if(segment_launch_uncertain){
'''.replace('SEG_CHECK','0' if config=='segment140_guarded' else '1').replace('SEG_CONTRAST','50.0f' if config=='segment140_strict' else '25.0f')+fallback+'\n        }else{\n'+replacement+'\n        }'
    src=src[:begin]+replacement+tail+src[end:]
    return src
base.patched=patch
if __name__=='__main__':
    import sys
    if '--start' in sys.argv:
        sys.argv.remove('--start')
        disturbance.start.main()
    else:
        if '--nominal' in sys.argv:
            sys.argv.remove('--nominal')
            previous_cases=disturbance.case_list
            disturbance.case_list=lambda mode:[x for x in previous_cases(mode) if x[0]=='nominal']
        disturbance.main()


