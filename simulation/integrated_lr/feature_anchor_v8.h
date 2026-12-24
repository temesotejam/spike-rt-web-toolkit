#ifndef FEATURE_ANCHOR_V8_H
#define FEATURE_ANCHOR_V8_H
#include "yaw_observer_v8.h"
/* Optical landmarks establish local references, never cause an edge swap.
 * Wheel and gyro headings remain independently logged. Corrections affect
 * future increments only; no discontinuity in turn/lap accumulators. */
typedef struct {
    unsigned zone, completed, blue_mask, final_seen;
    float good_s, e_mean,g_mean,t_mean,d_mean, clock_s;
    float e_ref,g_ref,t_ref,d_ref;
    float last_blue_mm, final_blue_s, final_black_s, final_blue_last;
    float g_error,e_error;
} feature_anchor_v8_t;
static inline void fa8_reset(feature_anchor_v8_t *a){*a=(feature_anchor_v8_t){0};}
static inline void fa8_pending_reset(feature_anchor_v8_t *a){
    a->zone=0;a->good_s=0;a->e_mean=a->g_mean=a->t_mean=a->d_mean=0;
}
static inline bool fa8_straight(feature_anchor_v8_t *a,yaw_observer_v8_t *o,
    unsigned zone,bool good,float e,float g,float mm,float dt,float sign){
    if(dt<=0||dt>.1f)return false;
    a->clock_s+=dt;
    if(!good || zone==0 || zone!=a->completed+1){
        fa8_pending_reset(a);return false;
    }
    if(a->zone!=zone){fa8_pending_reset(a);a->zone=zone;}
    if(a->good_s==0){a->e_mean=e;a->g_mean=g;a->t_mean=a->clock_s;a->d_mean=mm;}
    a->good_s+=dt;
    float f=dt/a->good_s;
    a->e_mean+=f*remainderf(e-a->e_mean,360);
    a->g_mean+=f*remainderf(g-a->g_mean,360);
    a->t_mean+=f*(a->clock_s-a->t_mean);
    a->d_mean+=f*(mm-a->d_mean);
    if(a->good_s<.85f)return false;
    if(zone>1){
        float sd=a->d_mean-a->d_ref, st=a->t_mean-a->t_ref;
        float expected=sign*90.0f*(zone-1);
        a->e_error=remainderf(a->e_mean-a->e_ref-expected,360);
        a->g_error=remainderf(a->g_mean-a->g_ref-expected,360);
        /* Confirm geometry independently of integrated angle. When a
         * landmark is very inconsistent, do not force a correction. */
        if(sd>600 && st>5 && fabsf(a->e_error)<(zone==2?22:45) &&
           fabsf(a->g_error)<(zone==2?22:45)){
            float er=copysignf(fmaxf(0,fabsf(a->e_error)-3),a->e_error);
            float gr=copysignf(fmaxf(0,fabsf(a->g_error)-3),a->g_error);
            o->e_per_mm_target=y8_clamp(.65f*er/sd,-.005f,.005f);
            o->g_target=y8_clamp(.65f*gr/st,-.55f,.55f);
        }
    }else{a->e_ref=a->e_mean;a->g_ref=a->g_mean;a->t_ref=a->t_mean;a->d_ref=a->d_mean;}
    a->completed=zone;fa8_pending_reset(a);return true;
}
/* Color-based local distance origin. Each mark can be accepted once, after
 * existing route evidence. Last blue on the final straight additionally
 * requires persistent blue followed by black (not one false blue sample). */
static inline bool fa8_blue(feature_anchor_v8_t *a,unsigned n,float mm){
    if(n<1 || n>4 || (a->blue_mask&(1U<<(n-1))) ||
       (n>1 && !(a->blue_mask&(1U<<(n-2)))))return false;
    a->blue_mask|=1U<<(n-1);a->last_blue_mm=mm;return true;
}
static inline bool fa8_final_blue(feature_anchor_v8_t *a,bool armed,bool blue,
    bool black,float mm,float dt){
    if(a->final_seen)return false;
    if(!armed){a->final_blue_s=a->final_black_s=0;return false;}
    if(blue){a->final_blue_s+=dt;a->final_black_s=0;a->final_blue_last=mm;}
    else if(black && a->final_blue_s>=.08f && mm-a->final_blue_last<85){
        a->final_black_s+=dt;
        if(a->final_black_s>=.10f && fa8_blue(a,4,a->final_blue_last)){
            a->final_seen=1;return true;
        }
    }else {a->final_blue_s=a->final_black_s=0;}
    return false;
}
#endif
