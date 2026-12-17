"""Post-calibration illumination and physical odometry disturbances.
No host truth passed to firmware. A/B uses corrected course start placement.
"""
import argparse,json,statistics,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import check_lr_competition as harness
import test_start_robustness as start
import test_calibrated_sensor_model as sens
from check_route_imu import prepare_headers
base=start.trial.base

# Candidate changes are temporary copies of the previous selected firmware.
LIGHT={'shared_fast':(.15,False,False),'shared_slow':(.35,False,False),
       'shared_freeze':(.15,True,False),'shared_cap':(.15,False,True)}
ODO={'weight70':.70,'weight85':.85,'weight30':.30}
COMBO={'shared_cross6_45':(45,False),'shared_cross6_55':(55,False),'shared_odom_gate':(0,True),'shared_cross6_45_gate':(45,True)}
for k in (*LIGHT,*ODO,*COMBO,'reanchor2','shared_anchor','shared_anchor3'):base.CONFIGS[k]=base.CONFIGS['ref_temporal_safe']
prev_patch=base.patched
def robustness_patch(src,config):
    if config in ('shared_anchor','shared_anchor3'):
        src=robustness_patch(src,'shared_fast')
        src=base.change(src,'    route_temporal_t temporal_state={0};',
            '    route_temporal_t temporal_state={0};\n    uint32_t temporal_anchor_us=0;\n    float temporal_anchor_mm=0;\n    unsigned temporal_anchor_ticks=0;')
        src=base.change(src,'                run_start_hrt = now_hrt;',
            '                run_start_hrt = now_hrt;\n                route_temporal_reset(&temporal_state); temporal_anchor_us=0; temporal_anchor_ticks=0;')
        src=base.change(src,'        if(!dist_gate)route_temporal_reset(&temporal_state);',
            '        if(!dist_gate){route_temporal_reset(&temporal_state);temporal_anchor_us=0;temporal_anchor_ticks=0;}')
        anchor='            if(temporal.restarted)++temporal_restart;'
        src=base.change(src,anchor,anchor+''' 
            /* Borrow odometry only soon after a direct, coherent line
             * observation. A conflicting/reset hypothesis loses its anchor. */
            if(temporal.restarted && !spatial.valid){temporal_anchor_us=0;temporal_anchor_ticks=0;}
            if(spatial.valid){
                if(temporal_anchor_ticks<12U)++temporal_anchor_ticks;
                if(temporal_anchor_ticks>=12U){
                    temporal_anchor_us=now_hrt;temporal_anchor_mm=odometry.distance_mm;
                }
            }else temporal_anchor_ticks=0;
            bool anchor_recent=temporal_anchor_us!=0U &&
                now_hrt-temporal_anchor_us<=250000U &&
                fabsf(odometry.distance_mm-temporal_anchor_mm)<=35.0f;''')
        src=base.change(src,'            if(!spatial.valid && temporal.valid && 0.250f>0.0f){',
            '            if(!spatial.valid && temporal.valid && anchor_recent && 0.250f>0.0f){')
        if config=='shared_anchor3':
            src=src.replace('temporal_anchor_ticks<12U','temporal_anchor_ticks<3U').replace('temporal_anchor_ticks>=12U','temporal_anchor_ticks>=3U')
        return src
    if config in COMBO:
        bias,gate=COMBO[config]
        src=robustness_patch(src,'shared_fast')
        if bias:
            src=base.change(src,'                    if (source_edge && crossing_event == 2U && elapsed >= LR_CROSS2_LATE_US)\n                        cross_bias = LR_CROSS2_LATE_BIAS;',f'''                    if (source_edge && crossing_event == 2U && elapsed >= LR_CROSS2_LATE_US)
                        cross_bias = LR_CROSS2_LATE_BIAS;
                    /* Still on the verified source edge: strengthen the
                     * correction without extending hard time/distance limits. */
                    if(source_edge && crossing_event==6U && elapsed>=700000U)
                        cross_bias={bias}.0f;''')
        if gate:
            src=base.change(src,'    unsigned ambient_coherent_ticks=0,ambient_shared_updates=0;',
                '    float odom_disagreement=0;\n    unsigned ambient_coherent_ticks=0,ambient_shared_updates=0;')
            src=base.change(src,'                run_start_hrt = now_hrt;',
                '                run_start_hrt = now_hrt;\n                odom_disagreement=0;')
            src=base.change(src,'            route_heading_update(&route_heading,route_yaw,route_yaw_rate,',
                '''            /* Signed rate mismatch, low pass to reject quantization. */
            if(gyro_valid)
                odom_disagreement+=dt/(0.20f+dt)*
                    (gyro_rate-route_yaw_rate-odom_disagreement);
            else odom_disagreement=0;
            route_heading_update(&route_heading,route_yaw,route_yaw_rate,''')
            src=base.change(src,'        const bool dist_gate=route_enabled && !recovery && !opposite &&',
                '        const bool dist_gate=route_enabled && fabsf(odom_disagreement)<2.0f && !recovery && !opposite &&')
        return src
    if config not in LIGHT and config not in ODO and config!='reanchor2':
        return prev_patch(src,config)
    src=prev_patch(src,'ref_temporal_safe')
    if config in ODO:
        return base.change(src,'gyro_yaw,gyro_rate,gyro_stamp,gyro_valid,ROUTE_IMU_WEIGHT);',
            f'gyro_yaw,gyro_rate,gyro_stamp,gyro_valid,{ODO[config]:.2f}f);')
    if config=='reanchor2':
        return base.change(src,'                if (corners_before == 0U && route_corner.initial_count == 1U)',
            '''                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==1U && !route_corner.turning && first_corner_mm>0 &&
                   odometry.distance_mm-first_corner_mm>=150.0f &&
                   odometry.distance_mm-first_corner_mm<=500.0f &&
                   fabsf(route_yaw_rate)<5.0f && fabsf(odometry.curvature_per_m)<0.6f &&
                   !blue_left && !blue_right && correct_boundary(
                      classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    float corr=clamp_float(route_corner.continuous_deg-route_corner.reference_deg,-12,12);
                    route_corner.reference_deg+=corr*dt/(0.5f+dt);
                }
                if (corners_before == 0U && route_corner.initial_count == 1U)''')
    tau,freeze,cap=LIGHT[config]
    src=base.change(src,'    float adaptive_black_left = 0.0f;',
        '    unsigned ambient_coherent_ticks=0,ambient_shared_updates=0;\n    uint32_t ambient_recent_hrt=0;\n    float adaptive_black_left = 0.0f;')
    src=base.change(src,'            adaptive_black_left = saved_calibration.black_left;',
        '            ambient_coherent_ticks=0; ambient_recent_hrt=0;\n            adaptive_black_left = saved_calibration.black_left;')
    src=base.change(src,'        const float ambient_alpha = clamp_float(dt / (0.75f + dt), 0.0f, 0.04f);',
    f'''        const float ambient_alpha = clamp_float(dt / (0.75f + dt), 0.0f, 0.04f);
        /* Use a common affine change only when both sensors provide
         * achromatic, same-direction endpoint residuals on a visible edge.
         * One partial-black sample cannot by itself move four endpoints. */
        const color_features_t raw_cl=rgb_to_color_features(&sample_left.rgb,preliminary_left);
        const color_features_t raw_cr=rgb_to_color_features(&sample_right.rgb,preliminary_right);
        const bool achromatic=raw_cl.s_pct<18.0f && raw_cr.s_pct<18.0f;
        const bool white_l=preliminary_left>preliminary_right;
        const float rw=white_l?filtered_left:filtered_right;
        const float rb=white_l?filtered_right:filtered_left;
        const float ew=white_l?adaptive_white_left:adaptive_white_right;
        const float eb=white_l?adaptive_black_right:adaptive_black_left;
        const float dw=rw-ew,db=rb-eb;
        const float prw=white_l?preliminary_left:preliminary_right;
        const float prb=white_l?preliminary_right:preliminary_left;
        const bool shared=achromatic && !recovery &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<18.0f &&
            prw>=45.0f && prb<=50.0f && prw-prb>=28.0f &&
            ew-eb>=20.0f && rw-rb>=22.0f &&
            fabsf(dw)>=4.5f && fabsf(db)>=0.8f && dw*db>0;
        if(shared){{if(ambient_coherent_ticks<12U)++ambient_coherent_ticks;}}
        else ambient_coherent_ticks=0U;
        if(ambient_coherent_ticks>=12U){{
            float g=clamp_float((rw-rb)/(ew-eb),.72f,1.28f);
            float off=clamp_float(rb-g*eb,-20.0f,20.0f);
            float a=dt/({tau:.2f}f+dt);
            adaptive_white_left+=a*((g-1)*adaptive_white_left+off);
            adaptive_white_right+=a*((g-1)*adaptive_white_right+off);
            adaptive_black_left+=a*((g-1)*adaptive_black_left+off);
            adaptive_black_right+=a*((g-1)*adaptive_black_right+off);
            ++ambient_shared_updates;ambient_recent_hrt=now_hrt;
        }}
        /* Leave existing endpoint learning in place except during a coherent
         * common shift; optional color freeze is a separate A/B candidate. */
        if(!shared && ({0 if freeze else 1} || achromatic)) {{''')
    src=base.change(src,'        /* Never allow the learned black/white span to collapse. */','''        }
        adaptive_black_left=clamp_float(adaptive_black_left,0.0f,95.0f);
        adaptive_black_right=clamp_float(adaptive_black_right,0.0f,95.0f);
        adaptive_white_left=clamp_float(adaptive_white_left,0.0f,100.0f);
        adaptive_white_right=clamp_float(adaptive_white_right,0.0f,100.0f);
        /* Never allow the learned black/white span to collapse. */''')
    if cap:
        src=base.change(src,'        float steering_limit = MAX_STEERING;','''        if(ambient_recent_hrt!=0U && now_hrt-ambient_recent_hrt<350000U &&
           base_speed>125)base_speed=125;
        float steering_limit = MAX_STEERING;''')
    src=base.change(src,'    syslog(LOG_NOTICE,"TEMP observer tracking=','''    syslog(LOG_NOTICE,"AMBIENT shared updates=%u",ambient_shared_updates);
    syslog(LOG_NOTICE,"TEMP observer tracking=''')
    return src
base.patched=robustness_patch

def light(offset=0,gain=0,asym=0,tint=0,flicker=0,noise=0,t=8,duration=105,ramp=.5,seed=1):
    return dict(HOST_LIGHT_OFFSET=str(offset),HOST_LIGHT_GAIN_DELTA=str(gain),
                HOST_LIGHT_ASYM=str(asym),HOST_LIGHT_TINT=str(tint),
                HOST_LIGHT_FLICKER=str(flicker),HOST_LIGHT_NOISE=str(noise),
                HOST_LIGHT_START_S=str(t),HOST_LIGHT_DURATION_S=str(duration),
                HOST_LIGHT_RAMP_S=str(ramp),HOST_LIGHT_SEED=str(seed))
def wheel(l=1,r=1,track=1,drift=0,sl=0,sr=0,t=20,duration=0,drop=0):
    return dict(HOST_WHEEL_SCALE_L=str(l),HOST_WHEEL_SCALE_R=str(r),
                HOST_TRACK_SCALE=str(track),HOST_GYRO_DRIFT_DPS=str(drift),
                HOST_SLIP_L=str(sl),HOST_SLIP_R=str(sr),HOST_SLIP_START_S=str(t),
                HOST_SLIP_DURATION_S=str(duration),HOST_GYRO_DROPOUT_START_S='30',
                HOST_GYRO_DROPOUT_LENGTH_S=str(drop))
SCREEN={
 'nominal':{}, 'offset_plus6':light(6),'offset_minus6':light(-6),
 'offset_plus12':light(12),'offset_minus12':light(-12),
 'gain_minus15':light(gain=-.15),'gain_plus12':light(gain=.12),
 'shadow':light(gain=-.25,t=24,duration=12,ramp=.3),
 'asymmetric':light(asym=5),'tinted':light(tint=6),
 'flicker_noise':light(flicker=4,noise=2),
 'flash':light(15,t=38,duration=1,ramp=.05),
 'common_scale_p3':wheel(1.03,1.03),'common_scale_m3':wheel(.97,.97),
 'wheel_skew':wheel(.985,1.015),'wheel_skew_rev':wheel(1.015,.985),
 'track_p4':wheel(track=1.04),'track_m4':wheel(track=.96),
 'gyro_drift':wheel(drift=.6),'gyro_drift_rev':wheel(drift=-.6),
 'gyro_gap':wheel(drop=2),'slip_curve':wheel(sl=.22,sr=.04,t=27,duration=.7),
 'slip_both':wheel(sl=.25,sr=.25,t=54,duration=.9),
 'compound1':{**light(5,gain=-.08,flicker=2,noise=1),**wheel(.99,1.01,1.02,.3)},
 'compound2':{**light(-6,gain=.05,asym=2,noise=1,t=35,duration=38),**wheel(1.01,.99,.98,-.3,.13,.02,39,.5)},
 'compound3':{**light(7,tint=3,noise=1,t=12,duration=85),**wheel(1.025,1.02,1.03,.4,0,.14,49,.5,1)},
}
def case_list(mode):
    if mode=='isolate_empirical':
        _,p,e=next(x for x in case_list('measured_envelope') if x[0]=='empirical3_2')
        return [('both',p,e),('light_only',p,{k:v for k,v in e.items() if not k.startswith('HOST_GYRO_')}),
                ('gyro_only',p,{k:v for k,v in e.items() if not k.startswith('HOST_LIGHT_')}),
                ('neither',p,{k:v for k,v in e.items() if not k.startswith(('HOST_LIGHT_','HOST_GYRO_'))})]
    if mode=='screen':return [(label,sens.DEFAULT,case) for label,case in SCREEN.items()]
    if mode=='measured_envelope':
        # Prior real logs show encoder/gyro final disagreement up to 25.9 deg
        # over 7.337 m. A +/-0.45% differential wheel perturbation or a
        # +/-0.30 dps gyro drift independently give similar-order divergence.
        # They are hypotheses, not an identification of the actual source.
        result=[]
        for i,p in enumerate(sens.PROFILES):
            for j,(l,r,drift,off,gain,asym) in enumerate([
              (.9955,1.0045,0,2,-.025,.5),
              (1.0045,.9955,0,-3,.015,-.5),
              (1,1,.30,3,.025,.6),
              (1,1,-.30,-2,-.035,-.6),
              (.9975,1.0025,-.15,1,-.04,.3),
              (1.0025,.9975,.15,-1,.04,-.3)]):
                e={**light(off,gain,asym,(-.8,.8,0)[(i+j)%3],1,.6,t=13+4*j,duration=85,ramp=1.5,seed=991+17*i+j),
                   **wheel(l,r,1,drift),'HOST_START_HEADING_DEG':str((-2,2,0,1,-1,0)[j])}
                result.append((f'empirical{i}_{j}',p,e))
        return result
    if mode=='subtle':
        result=[]
        for i,p in enumerate(sens.PROFILES):
            for j,(off,g,asym,tint,flicker,noise) in enumerate([
                (2,-.02,.5,1,1,.5),(-3,.02,-.8,-1,1,.5),
                (3,.035,1,0,1.5,.8),(-2,-.04,0,1,1,.8),
                (0,-.06,.5,0,1,1),(4,0,-.6,-1,1,.5)]):
                k=(i+j)%3
                e={**light(off,g,asym,tint,flicker,noise,t=9+7*j,duration=70+4*j,ramp=1.0+.25*i,seed=701+17*i+j),
                   **wheel((.99,1,1.015)[k],(1.01,1,1.015)[k],(1.01,1,.99)[k],(.25,0,-.25)[k],
                             sl=.08 if j==0 else 0,sr=.08 if j==1 else 0,t=29+2*j,duration=.35 if j<2 else 0),
                   'HOST_START_HEADING_DEG':str((-3,3,0,-2,2,0)[j])}
                result.append((f'subtle{i}_{j}',p,e))
        return result
    if mode=='tune':
        names=['nominal','offset_plus12','offset_minus12','gain_minus15','shadow','tinted','flicker_noise','wheel_skew','wheel_skew_rev','gyro_drift','gyro_drift_rev','compound1','compound2','compound3']
        return [(label,sens.DEFAULT,SCREEN[label]) for label in names]
    # Deterministic fresh mixed cases, independent of the above screen.
    result=[]
    for i,p in enumerate(sens.PROFILES):
        for j,(offset,gain,asym,tint,noise,l,r,track,drift) in enumerate([
            (4,-.06,1,2,1,.993,1.012,1.015,.25),
            (-5,.04,-2,-2,1,1.012,.993,.985,-.25),
            (9,-.10,0,0,1,1.02,1.02,1.01,.15),
            (-8,-.05,2,2,2,.98,.98,.99,-.15),
        ]):
            e={**light(offset,gain,asym,tint,2,noise,t=10+6*j,duration=60+5*j,ramp=.3+.15*i,seed=101+13*i+j),
               **wheel(l,r,track,drift,sl=.08 if j==0 else 0,sr=.08 if j==1 else 0,t=29+3*j,duration=.4 if j<2 else 0,drop=.5 if j==3 else 0),
               'HOST_START_HEADING_DEG':str((-3,3,2,-2)[j]),
               'HOST_START_FORWARD_MM':str((-4,0,-6,0)[j])}
            result.append((f'fresh{i}_{j}',p,e))
    return result

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--app',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--mode',choices=['screen','tune','holdout','subtle','measured_envelope','isolate_empirical'],default='screen')
    ap.add_argument('--configs',nargs='+',default=['ref_temporal_safe'])
    ap.add_argument('--routes',nargs='+',default=['left_route','right_route'])
    ap.add_argument('--workers',type=int,default=8)
    a=ap.parse_args();tests=case_list(a.mode);out=[]
    with tempfile.TemporaryDirectory() as td:
        w=Path(td);prepare_headers(w);harness.prepare_rasters(w)
        exes={(c,p):base.compile_app(a.app.resolve(),w,c,p) for c in a.configs for p in sorted(set(p for _,p,_ in tests))}
        with ThreadPoolExecutor(max_workers=a.workers) as pool:
            fs={}
            for c in a.configs:
                for route in a.routes:
                    for label,p,extra in tests:
                        env={**sens.env(p,3.5,.2),'HOST_START_LATERAL_MM':'28' if route=='right_route' else '0',**extra}
                        fs[pool.submit(harness.run,exes[c,p],'width20',route,label,env)]=(c,route,label,p,extra)
            for i,f in enumerate(as_completed(fs),1):
                c,r,label,p,extra=fs[f]
                out.append(dict(config=c,route=r,label=label,profile=p,disturbance=extra,**f.result()))
                if i%20==0:print('PROGRESS',i,len(fs),flush=True)
    out.sort(key=lambda x:(x['config'],x['route'],x['label']))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(dict(mode=a.mode,results=out),indent=2))
    for c in a.configs:
        for r in a.routes:
            v=[x for x in out if x['config']==c and x['route']==r];ok=[x for x in v if x['ok']]
            print(c,r,len(ok),len(v),'median',statistics.median(x['time'] for x in ok) if ok else None,
                  'failures',[(x['label'],x['events'],x['hits'],x['reason']) for x in v if not x['ok']],flush=True)
if __name__=='__main__':main()
