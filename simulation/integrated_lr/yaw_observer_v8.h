#ifndef YAW_OBSERVER_V8_H
#define YAW_OBSERVER_V8_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Relative, optical-gated run calibration; not an absolute heading sensor.
 * Estimate slowly from a long verified straight, freeze learning everywhere
 * else. Compensate only the identifiable differential trend, assigning most
 * to the source with larger observed drift. Never force a route transition.
 * Mounted 80mm forward; no hidden pose or map coordinates. */
typedef struct {
    bool initialized, last_valid;
    float last_e,last_g,last_mm;
    float e_rel,g_rel,mm_rel;
    float elapsed, good, sum_t,sum_t2,sum_e,sum_g,sum_te,sum_tg;
    unsigned n, windows;
    float g_target,e_per_mm_target,g_bias,e_per_mm;
    float g_off,e_off;
    float last_e_slope,last_g_slope,last_resid,last_good_fraction;
} yaw_observer_v8_t;
static inline float y8_clamp(float v,float a,float b){return fmaxf(a,fminf(b,v));}
static inline void y8_reset(yaw_observer_v8_t *o){*o=(yaw_observer_v8_t){0};}
static inline void y8_window_reset(yaw_observer_v8_t *o){
    o->e_rel=o->g_rel=o->mm_rel=o->elapsed=o->good=0;
    o->sum_t=o->sum_t2=o->sum_e=o->sum_g=o->sum_te=o->sum_tg=0;
    o->n=0;
}
/* dt = actual controller interval; distance is signed encoder travel.
 * learn_zone is distinct from sample quality; leave zone or lose a gyro
 * source and abort window, without changing learned correction. */
static inline bool y8_update(yaw_observer_v8_t *o,float e,float g,float mm,float dt,
                             bool gyro_valid,bool learn_zone,bool optical_good)
{
    if(!isfinite(e)||!isfinite(g)||!isfinite(mm)||!isfinite(dt)||
        dt<=0||dt>.15f){y8_window_reset(o);o->initialized=false;return false;}
    if(!o->initialized){
        o->last_e=e;o->last_g=g;o->last_mm=mm;o->initialized=true;
        o->last_valid=gyro_valid;return false;
    }
    float de=remainderf(e-o->last_e,360),dg=remainderf(g-o->last_g,360),ds=mm-o->last_mm;
    bool valid=gyro_valid&&o->last_valid&&fabsf(de)<360*dt+2&&fabsf(dg)<360*dt+2&&fabsf(ds)<800*dt+4;
    o->last_e=e;o->last_g=g;o->last_mm=mm;o->last_valid=gyro_valid;
    if(!valid){y8_window_reset(o);return false;}
    /* Ramped changes affect future increments only. No jumps or rewrites. */
    float a=dt/(1+dt);
    o->g_bias+=a*(o->g_target-o->g_bias);
    o->e_per_mm+=a*(o->e_per_mm_target-o->e_per_mm);
    o->g_off+=o->g_bias*dt;
    o->e_off+=o->e_per_mm*ds;
    if(!learn_zone || ds < -1 || fabsf(de)>32*dt+1 || fabsf(dg)>32*dt+1){
        y8_window_reset(o);return false;
    }
    o->elapsed+=dt;o->good+=optical_good?dt:0;
    o->e_rel+=de;o->g_rel+=dg;o->mm_rel+=ds;
    float t=o->elapsed;
    /* Use all angular samples in a qualified window to average encoder
     * quantization. Data gaps, curves or recovery abort the whole window. */
    o->sum_t+=t;o->sum_t2+=t*t;o->sum_e+=o->e_rel;o->sum_g+=o->g_rel;
    o->sum_te+=t*o->e_rel;o->sum_tg+=t*o->g_rel;o->n++;
    if(t<6.0f)return false;
    float denom=o->n*o->sum_t2-o->sum_t*o->sum_t;
    float speed=o->mm_rel/t,qual=o->good/t;
    if(denom<=0||speed<55||speed>400||qual<.70f){y8_window_reset(o);return false;}
    float es=(o->n*o->sum_te-o->sum_t*o->sum_e)/denom;
    float gs=(o->n*o->sum_tg-o->sum_t*o->sum_g)/denom;
    float residual=gs-es;
    o->last_e_slope=es;o->last_g_slope=gs;o->last_resid=residual;o->last_good_fraction=qual;
    if(fabsf(es)<1.5f&&fabsf(gs)<1.5f&&fabsf(residual)<1.25f){
        /* Deadband protects the latest near-agreeing measurement; do not
         * compensate random fluctuation. Attribution is only a hypothesis.
         * When optical straight favors one source, split at most 85/15. */
        float alpha=y8_clamp(.5f+.35f*(fabsf(gs)-fabsf(es))/
                            fmaxf(.20f,fabsf(residual)),.15f,.85f);
        float res=fabsf(residual)<.12f?0:y8_clamp(residual,-.70f,.70f);
        float gt=alpha*res;
        float et=-(1-alpha)*res/speed;
        o->g_target=y8_clamp(o->windows?.55f*o->g_target+.45f*gt:gt,-.60f,.60f);
        o->e_per_mm_target=y8_clamp(o->windows?.55f*o->e_per_mm_target+.45f*et:et,-.006f,.006f);
        o->windows++;
        y8_window_reset(o);return true;
    }
    y8_window_reset(o);return false;
}
#endif
