"""Overall L/R speed, preserving strict line/route/stop checks.
Host experiments only; uses same main firmware revision and sensor model.
"""
import test_lr_speed_stability as previous

base = previous.base
PARENT = 'lr_r_only_odo16_l80'
patch_previous = base.patched

# (final-window end, arc mode, arc multiplier increment)
CONFIGS = {
    'global_final1150': (1150, '', 0),
    'global_final1300': (1300, '', 0),
    'global_arc_small20': (0, 'small', .20),
    'global_arc_small35': (0, 'small', .35),
    'global_arc_all20': (0, 'all', .20),
    'global_arc_all35': (0, 'all', .35),
    'global_arc_outer30': (0, 'outer', .30),
    'global_quick25': (0, 'all', .25),
    'global_quick40': (0, 'all', .40),
    'global_quick55': (0, 'all', .55),
    'global_quick40_final': (1300, 'all', .40),
    'global_r_quick40': (0, 'all', .40),
    'global_r_arc20': (0, 'all', .20),
    'global_r_ref': (0, '', 0),
    'global_r_cap65': (0, '', 0),
    'global_r_cap85': (0, '', 0),
    'global_r_ref_cap85': (0, '', 0),
    'global_l_t6_230': (0, '', 0),
    'global_l_t6_240': (0, '', 0),
    'global_l_final_t6': (1300, '', 0),
    'global_l_outer_t6': (1300, 'outer', .30),
    'global_lr_balanced': (1300, 'combined', .30),
    'global_lr_guarded': (1300, 'combined', .30),
    'global_lr_safe': (1300, 'outer', .30),
    'global_lr_ref_only': (1300, '', 0),
    'global_final1300_small20': (1300, 'small', .20),
}
for name in CONFIGS:
    base.CONFIGS[name] = base.CONFIGS[PARENT]

def patch(src, config):
    if config not in CONFIGS:
        return patch_previous(src, config)
    final, arc, gain = CONFIGS[config]
    combo=config.startswith('global_lr_')
    src = patch_previous(src, PARENT)
    if final:
        # Extend only a landmark-anchored straight window, leaving a
        # substantial taper and the existing sensor/heading/steering gates.
        src = base.change(src, 'odometry.distance_mm-final_corner_mm>=500.0f)',
                          'odometry.distance_mm-final_corner_mm>=(right_boundary?500.0f:350.0f))' if combo else 'odometry.distance_mm-final_corner_mm>=350.0f)')
        src = base.change(src, '(800.0f-(odometry.distance_mm-final_corner_mm))/180.0f',
                          f'((right_boundary?800.0f:{final}.0f)-(odometry.distance_mm-final_corner_mm))/(right_boundary?180.0f:350.0f)' if combo else f'({final}.0f-(odometry.distance_mm-final_corner_mm))/350.0f')
    if arc:
        # Existing R speed behavior is retained outside the selected sector.
        # Additional scaling requires a visible expected edge, no recovery,
        # junction uncertainty or crossing. Differential ratio is preserved.
        sector = {'small':'route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE',
                  'outer':'route_seq.state==ROUTE_SEQ_WAIT_FINAL_90',
                  'all':'(route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE || route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE || route_seq.state==ROUTE_SEQ_WAIT_FINAL_90)',
                  'combined':'(route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 || (right_boundary && (route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE || route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE)))'}[arc]
        if config.startswith('global_r_'):
            sector = f'(right_boundary && ({sector}))'
        if config.startswith('global_l_') or config=='global_lr_safe':
            sector = f'(!right_boundary && ({sector}))'
        src = base.change(src, '        const bool arc_sector=route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE ||',
             f'        const bool more_arc=({sector});\n        const bool arc_sector=more_arc || route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE ||')
        src = base.change(src, '(0 || right_boundary) && speed_contrast>=35.0f',
                          '(more_arc || right_boundary) && speed_contrast>=(more_arc?28.0f:35.0f)')
        src = base.change(src, 'fabsf(odometry.curvature_per_m)<8.0f && abs_error<28.0f &&',
                          'fabsf(odometry.curvature_per_m)<8.0f && abs_error<(more_arc?34.0f:28.0f) &&')
        src = base.change(src, 'fabsf(derivative_filtered)<350.0f && left_speed>0 && right_speed>0;',
                          'fabsf(derivative_filtered)<(more_arc?450.0f:350.0f) && left_speed>0 && right_speed>0;')
        src = base.change(src, 'float want_arc=arc_speed_ready>=30U?0.300f*\n            clamp_float((28.0f-abs_error)/12.0f,0,1):0;',
             f'float want_arc=arc_speed_ready>=30U?(more_arc?{gain:.3f}f:0.300f)*\n            clamp_float(((more_arc?34.0f:28.0f)-abs_error)/12.0f,0,1):0;')
        src = base.change(src, '(float)MAX_WHEEL_SPEED/fmaxf(hi_arc,1)',
                          '(more_arc?250.0f:(float)MAX_WHEEL_SPEED)/fmaxf(hi_arc,1)')
    if config.startswith('global_quick') or config=='global_r_quick40':
        # Reduce qualification delay only when the expected edge persists.
        # Immediately cancel on loss of confidence; no blind driving.
        src = base.change(src,'if(arc_speed_ready<30U)', 'if(arc_speed_ready<12U)')
        src = base.change(src,'arc_speed_ready>=30U?', 'arc_speed_ready>=12U?')
        src = base.change(src,'arc_speed_ratio+0.8f*dt','arc_speed_ratio+1.8f*dt')
        src = base.change(src,'(more_arc?28.0f:35.0f)','(more_arc?30.0f:35.0f)')
    if config in ('global_lr_balanced','global_lr_guarded'):
        src=base.change(src,'if(arc_speed_ready<30U)', 'if(arc_speed_ready<(right_boundary?12U:30U))')
        src=base.change(src,'arc_speed_ready>=30U?', 'arc_speed_ready>=(right_boundary?12U:30U)?')
        src=base.change(src,'(more_arc?0.300f:0.300f)', '(more_arc && right_boundary?0.400f:0.300f)')
        src=base.change(src,'arc_speed_ratio+0.8f*dt','arc_speed_ratio+(right_boundary?1.8f:0.8f)*dt')
        src=base.change(src,'(more_arc?28.0f:35.0f)','(more_arc?(right_boundary?30.0f:28.0f):35.0f)')
    if config.startswith('global_r_ref') or combo:
        src = base.change(src,'                if (corners_before == 0U && route_corner.initial_count == 1U)', 
            """                /* A known straight after the first observed corner
                 * provides a local reference independent of integrated yaw
                 * since launch. Require a matched line, low measured rates,
                 * and no branch or recovery before updating. */
                if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==1U && !route_corner.turning && first_corner_mm>0 &&
                   odometry.distance_mm-first_corner_mm>=150.0f &&
                   odometry.distance_mm-first_corner_mm<=600.0f &&
                   fabsf(route_yaw_rate)<5.0f && fabsf(odometry.curvature_per_m)<0.6f &&
                   !blue_left && !blue_right && correct_boundary(
                      classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    float corr=clamp_float(route_corner.continuous_deg-route_corner.reference_deg,-12,12);
                    route_corner.reference_deg+=corr*dt/(0.5f+dt);
                }
                if (corners_before == 0U && route_corner.initial_count == 1U)""")
    if config.endswith('cap65') or config.endswith('cap85'):
        cap=.65 if config.endswith('cap65') else .85
        src=base.change(src,'        /* Never allow the learned black/white span to collapse. */',f"""
        /* Do not train the black endpoint on a prolonged partially white
         * edge until it becomes effectively indistinguishable from white.
         * Keep a minimum fraction of the original calibrated contrast. */
        if(right_boundary){{
            adaptive_black_left=fminf(adaptive_black_left,
                saved_calibration.black_left+{cap:.2f}f*(saved_calibration.white_left-saved_calibration.black_left));
            adaptive_black_right=fminf(adaptive_black_right,
                saved_calibration.black_right+{cap:.2f}f*(saved_calibration.white_right-saved_calibration.black_right));
        }}
        /* Never allow the learned black/white span to collapse. */""")
    if config.startswith('global_l_t6') or config in ('global_l_final_t6','global_l_outer_t6') or combo:
        mm=240 if config.endswith('240') else 230
        # For the L late switch, add at most 10/20 mm only when
        # independent heading sources have substantial disagreement.
        # Keep original physical edge confirmation/timeouts unchanged.
        src=base.change(src,'const float target_mm = route_seq.state == ROUTE_SEQ_WAIT_T6 ? ROUTE_T6_DIST_MM : ROUTE_T7_DIST_MM;',
            f"""float t6_dist=ROUTE_T6_DIST_MM;
#if ROUTE_IMU_HEADING
                if(!right_boundary && gyro_valid &&
                   fabsf(remainderf(gyro_yaw-odometry.heading_rad*ODOM_RAD_TO_DEG,360.0f))>30.0f)
                    t6_dist={mm}.0f;
#endif
                const float target_mm = route_seq.state == ROUTE_SEQ_WAIT_T6 ? t6_dist : ROUTE_T7_DIST_MM;""")
    if config=='global_lr_guarded':
        # A late switch changed because of yaw disagreement implies the
        # upcoming outer arc/crossing needs extra margin. Preserve the
        # original speed on that arc in L only, without resetting the
        # route state or weakening either line or crossing checks.
        src=base.change(src,'    unsigned arc_speed_ready=0;float arc_speed_ratio=0;',
            '    bool late_t6_uncertain=false;\n    unsigned arc_speed_ready=0;float arc_speed_ratio=0;')
        src=base.change(src,'arc_speed_ready=0;arc_speed_ratio=0;',
            'arc_speed_ready=0;arc_speed_ratio=0;late_t6_uncertain=false;')
        src=base.change(src,'                    t6_dist=230.0f;',
            '                    {t6_dist=230.0f;if(route_seq.state==ROUTE_SEQ_WAIT_T6)late_t6_uncertain=true;}')
        src=base.change(src,'        const bool more_arc=((',
            '        const bool more_arc=(right_boundary || !late_t6_uncertain) && ((')
    return src

base.patched = patch
if __name__ == '__main__':
    previous.main()
