"""Independent initial, middle (90-to-90) and final straight speed trials.
No host truth, route sequence relaxation, or crossing/goal changes.
"""
import test_global_speed as g
base=g.base
PARENT='global_lr_guarded'
parent_patch=base.patched
# (launch end, middle start/end, final start/end, ceiling dps,
# supplementary demand dps, ramp dps/s, steering scale, later requal cap)
SCHEDULES={
 'straight_middle500':(1900,180,1250,350,1300,500,315,300,0,0),
 'straight_middle540':(1900,180,1300,350,1300,540,355,350,0,0),
 'straight_final500':(1900,280,1100,250,1350,500,315,300,0,0),
 'straight_all460':(1950,180,1250,250,1350,460,275,250,0,0),
 'straight_all500':(1950,180,1250,250,1350,500,315,300,0,0),
 'straight_all550':(2000,180,1300,250,1400,550,365,350,0,0),
 'straight_all500_ratio':(1950,180,1250,250,1350,500,315,300,1,0),
 'straight_all500_requal':(1950,180,1250,250,1350,500,315,300,0,350),
 'straight_soft460':(1950,180,1250,250,1350,460,275,250,0,0),
 'straight_soft500':(1950,180,1250,250,1350,500,315,300,0,0),
 'straight_soft500_requal':(1950,180,1250,250,1350,500,315,300,0,350),
 'straight_later500':(1900,180,1250,250,1350,500,315,300,0,0),
 'straight_later500_damp1':(1900,180,1250,250,1350,500,315,300,0,0),
 'straight_later500_damp2':(1900,180,1250,250,1350,500,315,300,0,0),
 'straight_later500_damp3':(1900,180,1250,250,1350,500,315,300,0,0),
 'straight_all500_damp2':(1950,180,1250,250,1350,500,315,300,0,0),
 'straight_requal330':(1900,280,1100,350,1300,405,220,200,0,330),
}
POST={
    'postblue420':(420,850,350),
    'postblue460':(460,900,350),
    'postblue500':(500,900,400),
    'postblue540':(540,950,400),
    'postblue500_early':(500,950,450),
}
PURE={
  # (sector, begin, end, taper, speed cap, extra demand, acceleration)
  'mid450':(2,200,1150,350,450,265,240),
  'mid480':(2,200,1200,400,480,295,250),
  'mid500':(2,180,1200,400,500,315,280),
  'mid460_early':(2,140,1150,350,460,275,240),
  'first460':(1,280,1900,350,460,275,240),
  'first500':(1,280,1900,350,500,315,280),
}
COMBINED={
 'sector_midpost':(False,480,500,200,180,1200,400),
 'sector_allpost':(True,480,500,200,180,1200,400),
 'sector_midpost_mild':(False,440,460,200,200,1150,390),
 'sector_allpost_mild':(True,440,460,200,200,1150,390),
}
LOCAL_MID={
 'midlocal460':(460,1050,250),
 'midlocal500':(500,1100,300),
 'midlocal500_long':(500,1200,300),
}
MID_GUARD={'midlocal_guard10':(10,1.0),'midlocal_guard15':(15,1.4),'midlocal_guard6':(6,.8)}
SELECTED_TRIALS={
 # L uses local confidence guard, R uses independent sector ceilings.
 'straight_lr_guard10_rall':('midlocal_guard10','sector_allpost'),
 'straight_lr_guard10_rmid':('midlocal_guard10','sector_midpost'),
 'straight_lr_guard10_rmild':('midlocal_guard10','sector_midpost_mild'),
 'straight_lr_guard15_rall':('midlocal_guard15','sector_allpost'),
 'straight_lr_guard6_rall':('midlocal_guard6','sector_allpost'),
 'straight_lr_post_rall':('postblue500_early','sector_allpost'),
 'straight_lr_post_rmid':('postblue500_early','sector_midpost'),
 'straight_lr_post_rmild':('postblue500_early','sector_midpost_mild'),
}
for k in (*SCHEDULES,*POST,*PURE,*COMBINED,*LOCAL_MID,*MID_GUARD,*SELECTED_TRIALS):base.CONFIGS[k]=base.CONFIGS[PARENT]
def patch(src,config):
    if config in SELECTED_TRIALS:
        lconfig,rconfig=SELECTED_TRIALS[config]
        first,lcap,rcap,lb,rb,end,taper=COMBINED[rconfig]
        src=patch(src,lconfig)
        if lconfig in MID_GUARD:
            src=base.change(src,'bool mid_ok=route_enabled && !segment_launch_uncertain && (right_boundary || !middle_odo_uncertain) &&',
                'bool mid_ok=route_enabled && !right_boundary && !segment_launch_uncertain && !middle_odo_uncertain &&')
        # Exact R sector schedule, exact previous L base schedule.
        src=base.change(src,'odometry.distance_mm-first_corner_mm>=280.0f)\n                segment_factor=clamp_float((1100.0f-(odometry.distance_mm-first_corner_mm))/300.0f,0,1);',
            f'odometry.distance_mm-first_corner_mm>=(right_boundary?{rb}.0f:280.0f))\n                segment_factor=clamp_float(((right_boundary?{end}.0f:1100.0f)-(odometry.distance_mm-first_corner_mm))/(right_boundary?{taper}.0f:300.0f),0,1);')
        src=base.change(src,'        float segment_demand=dist_near_ticks>=40U?',
            f"""        bool middle_boost=right_boundary && route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U;
        bool first_boost=right_boundary && {int(first)} && route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U;
        int32_t straight_ceiling=middle_boost?{rcap}:(first_boost?500:405);
        float straight_demand=middle_boost?{rcap-185}.0f:(first_boost?315.0f:220.0f);
        float straight_ramp=middle_boost?280.0f:(first_boost?280.0f:200.0f);
        float segment_demand=dist_near_ticks>=40U?""")
        src=base.change(src,'220.0f*segment_factor*clamp_float','straight_demand*segment_factor*clamp_float')
        src=base.change(src,'dist_extra+200.0f*dt','dist_extra+straight_ramp*dt')
        src=base.change(src,'int32_t headroom=405-','int32_t headroom=straight_ceiling-')
        return src
    if config in MID_GUARD:
        yaw,rate=MID_GUARD[config]
        src=patch(src,'midlocal460')
        src=base.change(src,'    unsigned postblue_ticks=0,midlocal_ticks=0;',
            '    bool middle_odo_uncertain=false;float middle_rate_residual=0;unsigned postblue_ticks=0,midlocal_ticks=0;')
        src=base.change(src,'midlocal_ticks=0;midlocal_add=0;',
            'midlocal_ticks=0;midlocal_add=0;middle_odo_uncertain=false;middle_rate_residual=0;')
        # Do not modify the parent's L launch/arc behavior; this latch
        # controls only the new middle-straight increment.
        src=base.change(src,'            route_heading_update(&route_heading,route_yaw,route_yaw_rate,',
            f"""            if(!right_boundary && gyro_valid){{
                middle_rate_residual+=dt/(0.25f+dt)*(gyro_rate-route_yaw_rate-middle_rate_residual);
                if(fabsf(middle_rate_residual)>{rate:.2f}f ||
                   fabsf(remainderf(gyro_yaw-route_yaw,360.0f))>{yaw:.1f}f)
                    middle_odo_uncertain=true;
            }}
            route_heading_update(&route_heading,route_yaw,route_yaw_rate,""")
        src=base.change(src,'bool mid_ok=route_enabled && !segment_launch_uncertain &&',
            'bool mid_ok=route_enabled && !segment_launch_uncertain && (right_boundary || !middle_odo_uncertain) &&')
        return src
    if config in LOCAL_MID:
        cap,end,ramp=LOCAL_MID[config]
        src=patch(src,'postblue500_early')
        src=base.change(src,'unsigned postblue_ticks=0;float postblue_add=0;',
            'unsigned postblue_ticks=0,midlocal_ticks=0;float postblue_add=0,midlocal_add=0;')
        src=base.change(src,'postblue_ticks=0;postblue_add=0;',
            'postblue_ticks=0;postblue_add=0;midlocal_ticks=0;midlocal_add=0;')
        anchor='        /* Distinct final straight after the final blue marking.'
        return base.change(src,anchor,f"""        /* Additional middle-straight acceleration only on very strong
         * direct line and low-curvature evidence. Preserve the previous
         * speed outside this local window and after any uncertainty. */
        float mid_rel=odometry.distance_mm-first_corner_mm;
        bool mid_ok=route_enabled && !segment_launch_uncertain &&
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
            route_corner.initial_count==1U && !route_corner.turning &&
            first_corner_mm>0.0f && mid_rel>=200.0f && mid_rel<{end}.0f &&
            dist_gate && spatial.near_edge && matched && !recovery &&
            recovery_resume_hrt==0U && abs_error<8.0f && fabsf(steering)<20.0f &&
            fabsf(derivative_filtered)<150.0f && fabsf(odometry.curvature_per_m)<0.55f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<7.0f &&
            fabsf(route_heading.rate_dps)<9.0f &&
            (active_right_boundary?normalized_right-normalized_left:
                normalized_left-normalized_right)>65.0f;
        if(mid_ok){{if(midlocal_ticks<24U)++midlocal_ticks;}}else midlocal_ticks=0;
        float mid_conf=fminf(clamp_float((8.0f-abs_error)/4.0f,0,1),
                             clamp_float((7.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/4.0f,0,1));
        float mid_taper=clamp_float(({end}.0f-mid_rel)/350.0f,0,1);
        float mid_max=(float)(left_speed>right_speed?left_speed:right_speed);
        float mid_demand=midlocal_ticks>=24U?fmaxf(0,{cap}.0f-mid_max)*mid_conf*mid_taper:0;
        midlocal_add=fminf(mid_demand,midlocal_add+{ramp}.0f*dt);
        int32_t mid_extra=(int32_t)(midlocal_add+0.5f);
        left_speed+=mid_extra;right_speed+=mid_extra;
"""+anchor)
    if config in COMBINED:
        first,lcap,rcap,lb,rb,end,taper=COMBINED[config]
        src=patch(src,'postblue500_early')
        src=base.change(src,'odometry.distance_mm-first_corner_mm>=280.0f)\n                segment_factor=clamp_float((1100.0f-(odometry.distance_mm-first_corner_mm))/300.0f,0,1);',
            f'odometry.distance_mm-first_corner_mm>=(right_boundary?{rb}.0f:{lb}.0f))\n                segment_factor=clamp_float(({end}.0f-(odometry.distance_mm-first_corner_mm))/{taper}.0f,0,1);')
        src=base.change(src,'        float segment_demand=dist_near_ticks>=40U?',
            f"""        bool middle_boost=route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U;
        bool first_boost={int(first)} && route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U;
        int32_t straight_ceiling=middle_boost?(right_boundary?{rcap}:{lcap}):(first_boost?500:405);
        float straight_demand=middle_boost?(right_boundary?{rcap-185}.0f:{lcap-185}.0f):(first_boost?315.0f:220.0f);
        float straight_ramp=middle_boost?(right_boundary?280.0f:250.0f):(first_boost?280.0f:200.0f);
        float segment_demand=dist_near_ticks>=40U?""")
        src=base.change(src,'220.0f*segment_factor*clamp_float','straight_demand*segment_factor*clamp_float')
        src=base.change(src,'dist_extra+200.0f*dt','dist_extra+straight_ramp*dt')
        src=base.change(src,'int32_t headroom=405-','int32_t headroom=straight_ceiling-')
        return src
    if config in PURE:
        sector,begin,end,taper,cap,extra,ramp=PURE[config]
        src=parent_patch(src,PARENT)
        # All unrelated sectors remain byte-identical in their formulas.
        if sector==2:
            selector='route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U'
            src=base.change(src,'odometry.distance_mm-first_corner_mm>=280.0f)\n                segment_factor=clamp_float((1100.0f-(odometry.distance_mm-first_corner_mm))/300.0f,0,1);',
                f'odometry.distance_mm-first_corner_mm>={begin}.0f)\n                segment_factor=clamp_float(({end}.0f-(odometry.distance_mm-first_corner_mm))/{taper}.0f,0,1);')
        else:
            selector='route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U'
            src=base.change(src,'odometry.distance_mm>=280.0f)\n                segment_factor=clamp_float((1900.0f-odometry.distance_mm)/350.0f,0,1);',
                f'odometry.distance_mm>={begin}.0f)\n                segment_factor=clamp_float(({end}.0f-odometry.distance_mm)/{taper}.0f,0,1);')
        src=base.change(src,'        float segment_demand=dist_near_ticks>=40U?',
            f'        bool selected_straight=({selector});\n        float segment_demand=dist_near_ticks>=40U?')
        src=base.change(src,'220.0f*segment_factor*clamp_float',f'(selected_straight?{extra}.0f:220.0f)*segment_factor*clamp_float')
        src=base.change(src,'dist_extra+200.0f*dt',f'dist_extra+(selected_straight?{ramp}.0f:200.0f)*dt')
        src=base.change(src,'int32_t headroom=405-',f'int32_t headroom=(selected_straight?{cap}:405)-')
        return src
    if config in POST:
        cap,end,ramp=POST[config]
        src=parent_patch(src,PARENT)
        src=base.change(src,'    unsigned arc_speed_ready=0;float arc_speed_ratio=0;',
            '    unsigned postblue_ticks=0;float postblue_add=0;\n    unsigned arc_speed_ready=0;float arc_speed_ratio=0;')
        src=base.change(src,'arc_speed_ready=0;arc_speed_ratio=0;late_t6_uncertain=false;',
            'arc_speed_ready=0;arc_speed_ratio=0;late_t6_uncertain=false;postblue_ticks=0;postblue_add=0;')
        anchor='        /* Curvature-preserving speed boost: use observable expected edge'
        return base.change(src,anchor,f"""        /* Distinct final straight after the final blue marking.
         * Landmark-relative range, taper before red, and direct optical
         * evidence; no need to trust the integrated global pose.
         * Add only common-mode speed that fits the requested ceiling.
         * This does not clear launch/arc uncertainty or change goal logic. */
        float post_rel=odometry.distance_mm-lr_last_blue_mm;
        bool post_ok=route_enabled && route_seq.state==ROUTE_SEQ_DONE &&
            route_cross.status==EDGE_ACQUIRED && lr_final_blue_seen &&
            final_corner_mm>0.0f && post_rel>={80 if config.endswith('early') else 120}.0f && post_rel<{end}.0f &&
            dist_gate && spatial.near_edge && matched && !recovery &&
            recovery_resume_hrt==0U && !blue_junction_override &&
            base_speed>=135 && abs_error<18.0f && fabsf(steering)<40.0f &&
            fabsf(derivative_filtered)<250.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<13.0f &&
            fabsf(route_heading.rate_dps)<15.0f;
        if(post_ok){{if(postblue_ticks<20U)++postblue_ticks;}}else postblue_ticks=0;
        float post_conf=fminf(clamp_float((18.0f-abs_error)/10.0f,0,1),
                             clamp_float((13.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/7.0f,0,1));
        float post_limit=segment_launch_uncertain?{min(cap,405)}.0f:{cap}.0f;
        float post_taper=clamp_float(({end}.0f-post_rel)/350.0f,0,1);
        float post_max=(float)(left_speed>right_speed?left_speed:right_speed);
        float post_demand=postblue_ticks>=20U?fmaxf(0,post_limit-post_max)*post_conf*post_taper:0;
        postblue_add=fminf(post_demand,postblue_add+{ramp}.0f*dt);
        int32_t post_extra=(int32_t)(postblue_add+0.5f);
        left_speed+=post_extra;right_speed+=post_extra;
"""+anchor)
    if config not in SCHEDULES:return parent_patch(src,config)
    first,ms,me,fs,fe,cap,extra,ramp,ratio,requal=SCHEDULES[config]
    src=parent_patch(src,PARENT)
    # Keep the exact parent launch-uncertain path, unless testing a
    # separate bounded later-straight requalification path.
    old='''        float segment_factor=0.0f;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){'''
    src=base.change(src,old,'''        float segment_factor=0.0f;
        unsigned straight_sector=0;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){''')
    src=base.change(src,'            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f)\n                segment_factor=clamp_float((1900.0f-odometry.distance_mm)/350.0f,0,1);',
        f'''            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f){{
                straight_sector=1;
                segment_factor=clamp_float(({first}.0f-odometry.distance_mm)/350.0f,0,1);
            }}''')
    src=base.change(src,'''            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>=280.0f)
                segment_factor=clamp_float((1100.0f-(odometry.distance_mm-first_corner_mm))/300.0f,0,1);''',
        f'''            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>={ms}.0f){{
                straight_sector=2;
                segment_factor=clamp_float(({me}.0f-(odometry.distance_mm-first_corner_mm))/350.0f,0,1);
            }}''')
    src=base.change(src,'''        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>=(right_boundary?500.0f:350.0f))
            segment_factor=clamp_float(((right_boundary?800.0f:1300.0f)-(odometry.distance_mm-final_corner_mm))/(right_boundary?180.0f:350.0f),0,1);''',
        f'''        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>={fs}.0f){{
            straight_sector=3;
            segment_factor=clamp_float(({fe}.0f-(odometry.distance_mm-final_corner_mm))/350.0f,0,1);
        }}''')
    # Sector-specific variants preserve the parent cap/demand outside the
    # intended sector. The speed cap applies only to supplementary boost.
    if config.startswith('straight_middle'):
        capexpr=f'(straight_sector==2?{cap}:405)'
        extraexpr=f'(straight_sector==2?{extra}.0f:220.0f)'
        rampexpr=f'(straight_sector==2?{ramp}.0f:200.0f)'
    elif config.startswith('straight_later'):
        capexpr=f'(straight_sector>=2?{cap}:405)'
        extraexpr=f'(straight_sector>=2?{extra}.0f:220.0f)'
        rampexpr=f'(straight_sector>=2?{ramp}.0f:200.0f)'
    elif config.startswith('straight_final'):
        capexpr=f'(straight_sector==3?{cap}:405)'
        extraexpr=f'(straight_sector==3?{extra}.0f:220.0f)'
        rampexpr=f'(straight_sector==3?{ramp}.0f:200.0f)'
    else:capexpr=str(cap);extraexpr=f'{extra}.0f';rampexpr=f'{ramp}.0f'
    src=base.change(src,'220.0f*segment_factor*clamp_float',extraexpr+'*segment_factor*clamp_float')
    src=base.change(src,'dist_extra+200.0f*dt','dist_extra+'+rampexpr+'*dt')
    src=base.change(src,'int32_t headroom=405-','int32_t headroom='+capexpr+'-')
    if ratio:
        src=base.change(src,'''        left_speed+=spatial_add;right_speed+=spatial_add;
        }
        /* Curvature-preserving speed boost''','''        /* Preserve some steering authority as speed increases. */
        float steering_gain=1.0f+0.65f*spatial_add/fmaxf((left_speed+right_speed)*0.5f,100.0f);
        int32_t differential=clamp_int32((int32_t)((left_speed-right_speed)*0.5f*(steering_gain-1.0f)),-25,25);
        if(spatial_add>0){
            int32_t headroom2=500-(left_speed>right_speed?left_speed:right_speed);
            spatial_add=clamp_int32(spatial_add,0,headroom2>(differential>=0?differential:-differential)?headroom2-(differential>=0?differential:-differential):0);
        }
        left_speed+=spatial_add+differential;right_speed+=spatial_add-differential;
        }
        /* Curvature-preserving speed boost''')
    if requal:
        # Do not clear run-long uncertainty (arc acceleration still disabled).
        # In subsequent straight sectors only, allow limited acceleration
        # from direct stable line evidence, independent of accumulated yaw.
        src=base.change(src,'        if(segment_launch_uncertain){','''        bool later_straight_candidate=route_enabled &&
            ((route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U &&
              !route_corner.turning && first_corner_mm>0 &&
              odometry.distance_mm-first_corner_mm>=240.0f &&
              odometry.distance_mm-first_corner_mm<=1000.0f) ||
             (route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0 &&
              odometry.distance_mm-final_corner_mm>=350.0f &&
              odometry.distance_mm-final_corner_mm<=1200.0f));
        if(segment_launch_uncertain && !later_straight_candidate){''')
        src=base.change(src,'bool dist_speed_ok=dist_gate && spatial.near_edge && matched && segment_factor>0.0f &&',
            '''if(segment_launch_uncertain){
                float rel=straight_sector==2?odometry.distance_mm-first_corner_mm:odometry.distance_mm-final_corner_mm;
                segment_factor=fminf(segment_factor,clamp_float(((straight_sector==2?1000.0f:1200.0f)-rel)/320.0f,0,1));
            }
            bool dist_speed_ok=dist_gate && spatial.near_edge && matched && segment_factor>0.0f &&''')
        src=base.change(src,'int32_t headroom='+capexpr+'-',
                         f'int32_t headroom=(segment_launch_uncertain?{requal}:{capexpr})-')
    if config.startswith('straight_soft'):
        # Only in the middle/final straight windows: grade speed on
        # tracking confidence instead of one narrow binary cut-off.
        # Hard direct-edge, route, color and recovery gates are unchanged.
        src=base.change(src,'''            !recovery && recovery_resume_hrt==0U && base_speed>=150 &&
            abs_error<12.0f && fabsf(steering)<30.0f &&
            fabsf(derivative_filtered)<200.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<10.0f &&
            fabsf(route_heading.rate_dps)<12.0f;
        if(dist_speed_ok){if(dist_near_ticks<40U)++dist_near_ticks;}
        else dist_near_ticks=0U;
        float segment_demand=dist_near_ticks>=40U?''',
        '''            !recovery && recovery_resume_hrt==0U && base_speed>=(straight_sector>=2?135:150) &&
            abs_error<(straight_sector>=2?20.0f:12.0f) && fabsf(steering)<(straight_sector>=2?45.0f:30.0f) &&
            fabsf(derivative_filtered)<(straight_sector>=2?260.0f:200.0f) &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<(straight_sector>=2?14.0f:10.0f) &&
            fabsf(route_heading.rate_dps)<(straight_sector>=2?16.0f:12.0f);
        unsigned straight_ticks=straight_sector>=2?20U:40U;
        if(dist_speed_ok){if(dist_near_ticks<straight_ticks)++dist_near_ticks;}
        else dist_near_ticks=0U;
        float local_confidence=clamp_float((12.0f-abs_error)/6.0f,0,1);
        if(straight_sector>=2){
            local_confidence=clamp_float((20.0f-abs_error)/10.0f,0,1);
            local_confidence=fminf(local_confidence,clamp_float((45.0f-fabsf(steering))/20.0f,0,1));
            local_confidence=fminf(local_confidence,clamp_float((260.0f-fabsf(derivative_filtered))/120.0f,0,1));
            local_confidence=fminf(local_confidence,clamp_float((14.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/6.0f,0,1));
            local_confidence=fminf(local_confidence,clamp_float((16.0f-fabsf(route_heading.rate_dps))/8.0f,0,1));
        }
        float segment_demand=dist_near_ticks>=straight_ticks?''')
        src=base.change(src,'*segment_factor*clamp_float((12.0f-abs_error)/6.0f,0,1):0.0f;',
                         '*segment_factor*local_confidence:0.0f;')
    if 'damp' in config:
        kg=float(config[-1])
        src=base.change(src,'        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */',
            f"""#if ROUTE_SEQUENCE_EXPERIMENT
        /* Yaw-rate damping on locally observed straight portions.
         * Positive physical yaw is left; increase L-minus-R to oppose
         * that rotation. No heading reference from host or absolute map.
         * Disable well before turns, while crossing or in uncertainty. */
        bool damp_straight=route_enabled && matched && !recovery && !opposite &&
            recovery_resume_hrt==0U && !boundary_lost && !transition_uncertain &&
            !blue_left && !blue_right && !blue_junction_override &&
            route_cross.status!=EDGE_CROSSING && !route_settling && !route_partial &&
            ((route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U &&
              !route_corner.turning && first_corner_mm>0.0f &&
              odometry.distance_mm-first_corner_mm>=180.0f &&
              odometry.distance_mm-first_corner_mm<=1050.0f) ||
             (route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
              odometry.distance_mm-final_corner_mm>=350.0f &&
              odometry.distance_mm-final_corner_mm<=1100.0f));
        if(damp_straight && fabsf(route_heading.rate_dps)<25.0f && fabsf(error)<20.0f)
            steering+=clamp_float({kg:.1f}f*route_heading.rate_dps,-20.0f,20.0f);
#endif
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */""")
    return src
base.patched=patch
if __name__=='__main__':
    import sys
    if '--suite' in sys.argv:
        sys.argv.remove('--suite')
        import test_global_speed_suite as suite
        suite.main()
    else:g.previous.main()
