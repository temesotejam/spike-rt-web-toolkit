#ifndef ROUTE_TEMPORAL_OBSERVER_H
#define ROUTE_TEMPORAL_OBSERVER_H
#include "route_distance_observer.h"

/* Local straight-line hypothesis bank. Positions are signed perpendicular
 * line offsets at the sensor midpoint (positive right); heading is robot
 * heading relative to the local line tangent (positive left). It is not
 * global localization and does not assume an externally known line heading.
 * Each heading hypothesis carries a range of offsets, not a chosen point.
 * Model-conditioned ranges, NOT calibrated statistical confidence bounds. */
#define ROUTE_TEMPORAL_COUNT 13
typedef struct { float heading_deg,lo,hi; bool live; } route_temporal_hypothesis_t;
typedef struct {
    route_temporal_hypothesis_t h[ROUTE_TEMPORAL_COUNT];
    float last_mm,last_yaw,travel,age;
    unsigned updates;
    bool initialized,right;
} route_temporal_t;
typedef struct {
    float lo,hi,center,heading_lo,heading_hi;
    bool valid,near,tracking,restarted;
} route_temporal_result_t;
static inline void route_temporal_reset(route_temporal_t *s){*s=(route_temporal_t){0};}
static inline float route_temporal_sin(float d){return sinf(d*0.01745329252f);}
static inline bool route_temporal_interval(route_distance_observation_t o,bool right,float *lo,float *hi)
{
    if(!isfinite(o.lower_mm)||!isfinite(o.upper_mm)||o.upper_mm<o.lower_mm||
       (o.lower_mm==0&&o.upper_mm==0))return false;
    *lo=o.lower_mm-1.0f; *hi=o.upper_mm+1.0f; /* raster/model allowance */
    return right?*hi<0:*lo>0; /* refuse opposite/ambiguous side */
}
static inline void route_temporal_seed(route_temporal_t *s,float mm,float yaw,bool right,float lo,float hi)
{
    route_temporal_reset(s);s->initialized=true;s->right=right;s->last_mm=mm;s->last_yaw=yaw;
    for(unsigned i=0;i<ROUTE_TEMPORAL_COUNT;++i){
        s->h[i]=(route_temporal_hypothesis_t){-12.0f+2.0f*(float)i,lo,hi,true};
    }
}
/* Only call on locally straight, achromatic, non-junction and visible edge.
 * ds from encoder delta; yaw from fused relative IMU/encoder heading. A
 * known 35 mm sensor lead converts rotation into lateral displacement.
 * The initial heading grid is a bounded assumption, not a heading reading.
 * Process allowance grows with distance, heading-grid discretization and
 * local tangent uncertainty; expire history after 150mm/1.5s. */
static inline route_temporal_result_t route_temporal_update(route_temporal_t *s,
    bool eligible,route_distance_observation_t obs,bool right,float mm,float yaw,float dt)
{
    route_temporal_result_t r={0};
    float ol,oh;
    if(!eligible||!isfinite(mm)||!isfinite(yaw)||!isfinite(dt)||dt<=0||dt>.05f||
       !route_temporal_interval(obs,right,&ol,&oh)){route_temporal_reset(s);return r;}
    if(!s->initialized||s->right!=right){
        route_temporal_seed(s,mm,yaw,right,ol,oh);r.restarted=true;return r;
    }
    const float ds=mm-s->last_mm,dy=remainderf(yaw-s->last_yaw,360.0f);
    if(ds<-.25f||ds>20.0f||fabsf(dy)>5.0f||s->travel+fabsf(ds)>150.0f||s->age+dt>1.5f){
        route_temporal_seed(s,mm,yaw,right,ol,oh);r.restarted=true;return r;
    }
    s->last_mm=mm;s->last_yaw=yaw;s->travel+=fabsf(ds);s->age+=dt;++s->updates;
    float lo=1e6f,hi=-1e6f,hl=1e6f,hh=-1e6f;
    const float uncertainty=0.025f+fabsf(ds)*(0.022f+0.00020f*s->travel)+fabsf(dy)*0.12f;
    for(unsigned i=0;i<ROUTE_TEMPORAL_COUNT;++i){
        route_temporal_hypothesis_t *h=&s->h[i];if(!h->live)continue;
        float old=h->heading_deg,next=old+dy;h->heading_deg=next;
        if(fabsf(next)>20.0f){h->live=false;continue;}
        float shift=ds*route_temporal_sin((old+next)*.5f)+35.0f*(route_temporal_sin(next)-route_temporal_sin(old));
        h->lo=fmaxf(ol,h->lo+shift-uncertainty);
        h->hi=fminf(oh,h->hi+shift+uncertainty);
        if(h->lo>h->hi){h->live=false;continue;}
        lo=fminf(lo,h->lo);hi=fmaxf(hi,h->hi);hl=fminf(hl,next-1);hh=fmaxf(hh,next+1);
    }
    if(lo>hi){route_temporal_seed(s,mm,yaw,right,ol,oh);r.restarted=true;return r;}
    r.tracking=true;r.lo=lo;r.hi=hi;r.center=(lo+hi)*.5f;r.heading_lo=hl;r.heading_hi=hh;
    const float target=right?-12.0f:12.0f;
    r.valid=s->updates>=8&&s->travel>=15&&hi-lo<=6.0f;
    r.near=lo>=target-8&&hi<=target+8;
    return r;
}
#endif
