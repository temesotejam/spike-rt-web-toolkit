/* Simulation candidate: on invalid FIRST grid crossing only, return to the
 * white area before the observed pulse, shift toward the interior of the
 * bottom row, and remeasure the same physical line. Never count bad pulses.
 * Only the existing measured observations, turns, straight moves and peak
 * validator are used. No map truth / marker coordinates are available here. */
static double entry_bad_anchor,entry_inward_mm;
#include "robust_crossing_v4.h"
#include "robust_crossing.h"
static bool first_cross_window(Trial *c,bool axis_x,bool local,double initial_gate){
    if(post_policy>=4)return robust_window(c,axis_x,1,local,initial_gate);
    double budget=local?180.:(axis_x?600.:315.);
    for(int attempt=0;attempt<5;attempt++){
        stage(c,axis_x?(local?"x_remeasure":"x_measure"):"y_measure",attempt);
        if(!stop(c))return false;
        const double ref=c->o.yaw,start=c->o.enc,time=c->o.t;
        memset(c->pulse,0,sizeof(c->pulse));
        for(int j=0;j<2;j++)c->pulse[j].base=c->o.dark[j];
        bool seen=false;int color_ticks=0;
        entry_bad_anchor=INFINITY;
        const double gate=(attempt||local)?27.:initial_gate;
        for(int k=0;k<2000;k++){
            if(!step(c,GRID_SPEED,clip(5.0*(ref-c->o.yaw),-RAD(30),RAD(30))))return false;
            double progress=c->o.enc-start;
            for(int j=0;j<2;j++)if(!observe_pulse(c,&c->pulse[j],j,progress,gate))return false;
            // Bound movement once either sensor sees an actual candidate.
            // A ~20 mm stripe + sensor separation and modelling margin should
            // not require more than 55 mm of additional straight travel.
            double first=INFINITY;
            for(int j=0;j<2;j++)if(c->pulse[j].n>=2)first=fmin(first,c->pulse[j].data[0].s);
            if(axis_x&&isfinite(first)&&c->o.enc-first>55.){
                entry_bad_anchor=first;return fail(c,"pulse_too_long");
            }
            bool color=false;
            if(progress>=gate)for(int j=0;j<2;j++)
               if(c->o.colored[j]&&c->o.dark[j]-c->pulse[j].base>.16)color=true;
            if(axis_x&&color){
                if(++color_ticks>=3){
                   entry_bad_anchor=fmin(first,c->o.enc);return fail(c,"colored_crossing");
                }
            }else color_ticks=0;
            if(fabs(c->o.yaw-ref)>RAD(4))return fail(c,"heading_changed");
            if(c->pulse[0].state==2&&c->pulse[1].state==2){seen=true;break;}
            if(progress>budget||c->o.t-time>(local?8:20))break;
        }
        if(!seen)return fail(c,"line_not_seen");
        double a,b,ta,tb;
        if(!peak(c,&c->pulse[0],&a,&ta)||!peak(c,&c->pulse[1],&b,&tb))return false;
        double centre=(a+b)/2,angle=atan((b-a)/SPACING);
        if(!stop(c))return false;
        c->r.correction=DEG(angle);c->r.delta_ms=(tb-ta)*1000;
        if(fabs(angle)>RAD(22))return fail(c,"angle_unreliable");
        if(fabs(angle)<=RAD(.7)){
            c->last_anchor=centre;if(axis_x)c->r.x++;else c->r.y++;
            stage(c,"cross_accepted",attempt);return true;
        }
        if(attempt==4)break;
        c->r.retries++;
        double back=c->o.enc-centre+65.;
        if(back<30||back>150)return fail(c,"retry_back_distance");
        if(!move(c,-back,"retry_back")||!turn(c,.95*angle,"retry_align"))return false;
        budget=150.;
    }
    return fail(c,"retry_limit");
}
static bool recoverable_entry_reason(const char *s){
    return s&&(!strcmp(s,"pulse_too_long")||!strcmp(s,"colored_crossing")||
           !strcmp(s,"weak_pulse")||!strcmp(s,"pulse_width")||!strcmp(s,"line_not_seen"));
}
static bool first_cross_recover(Trial *c){
    entry_inward_mm=0;
    if(first_cross_window(c,true,false,260.))return true;
    for(int i=0;i<2;i++){
        const char *reason=c->r.reason;
        if(!recoverable_entry_reason(reason))return false;
        // An actual measured waveform must anchor the retry.
        double first=entry_bad_anchor;
        for(int j=0;j<2;j++)if(c->pulse[j].n>=2)
            first=fmin(first,c->pulse[j].data[0].s);
        if(!isfinite(first))return false;
        c->r.reason=NULL;
        if(!stop(c))return false;
        double retreat=c->o.enc-first+70.;
        if(retreat<35||retreat>220)return fail(c,"entry_recovery_bounds");
        fprintf(stderr,"INTEGRATED entry recovery %d reason=%s retreat_mm=%.2f\n",i+1,reason,retreat);
        c->r.retries++;
        if(!move(c,-retreat,"entry_recovery_back")||
           !turn(c,c->side*PI/2,"entry_shift_turn"))return false;
        double before=c->o.enc;
        double shift=28.;
        if(post_policy>=9){
            const double cap=.30*PITCH;
            double desired=(i==0 && !strcmp(reason,"colored_crossing") && entry_inward_mm<1.)?48.:28.;
            shift=fmin(desired,cap-entry_inward_mm);
            if(shift<18.)return fail(c,"entry_recovery_bounds");
        }
        if(!move(c,shift,"entry_shift_interior"))return false;
        entry_inward_mm+=fmax(0.,c->o.enc-before);
        /* First-line colored crossing means the bottom-row approach may
         * be angled toward its outer corner. Aim modestly inward on the
         * retry, before using valid dual-sensor waveform alignment. */
        double inward=(post_policy>=8 && i==0 && !strcmp(reason,"colored_crossing"))?RAD(post_policy>=9?6.:5.):0.;
        if(!turn(c,-c->side*(PI/2-inward),"entry_shift_restore"))return false;
        if(first_cross_window(c,true,true,27.))return true;
    }
    return false;
}

/* Each measured interior shift consumes part of the initial distance to
 * the first horizontal line. Rebase only the arming gate; the same
 * three distinct horizontal lines and peak criteria remain mandatory. */
static bool first_y_after_entry_shift(Trial *c){
    double gate=fmax(25.,85.-entry_inward_mm);
    fprintf(stderr,"INTEGRATED y gate_mm=%.2f measured_inward_mm=%.2f\n",gate,entry_inward_mm);
    return first_cross_window(c,false,false,gate);
}

/* Same bounded, sensor-anchored recovery for later vertical lines, only for
 * invalid measured waveforms. The line counter is not advanced on failure.
 * The cumulative shift budget is ~56 mm for policy 7/8, or 0.30 grid pitch
 * for policy 9; each next move is limited by measured prior shifts. */
static bool later_x_recover(Trial *c,int num){
    if(robust_window(c,true,num,false,155.))return true;
    for(int i=0;i<2 && entry_inward_mm<(post_policy>=9?.30*PITCH-18.:40.);i++){
        const char *reason=c->r.reason;
        if(!recoverable_entry_reason(reason))return false;
        double first=entry_bad_anchor;
        for(int j=0;j<2;j++)if(c->pulse[j].n>=2)first=fmin(first,c->pulse[j].data[0].s);
        if(!isfinite(first))return false;
        c->r.reason=NULL;if(!stop(c))return false;
        double retreat=c->o.enc-first+70.;
        if(retreat<35||retreat>220)return fail(c,"entry_recovery_bounds");
        c->r.retries++;
        if(!move(c,-retreat,"entry_recovery_back")||!turn(c,c->side*PI/2,"entry_shift_turn"))return false;
        double before=c->o.enc;
        double shift=post_policy>=9?fmin(28.,.30*PITCH-entry_inward_mm):28.;
        if(shift<18.)return fail(c,"entry_recovery_bounds");
        if(!move(c,shift,"entry_shift_interior"))return false;
        entry_inward_mm+=fmax(0.,c->o.enc-before);
        if(!turn(c,-c->side*PI/2,"entry_shift_restore"))return false;
        if(robust_window(c,true,num,true,27.))return true;
    }
    return false;
}
