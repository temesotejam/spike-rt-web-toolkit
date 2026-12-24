#ifndef ROUTE_DISTANCE_OBSERVER_ENSEMBLE_H
#define ROUTE_DISTANCE_OBSERVER_ENSEMBLE_H
#include "route_distance_observer.h"
/* Conservative uncertainty envelope for sigma 2.5/3.5/4.5 mm. Search
 * every position under each optical profile, retaining the union of
 * plausible offsets. Include +/-0.5mm position discretization margin.
 * No independent physical data supports these bounds yet. */
static inline float route_ensemble_reflection(unsigned model,unsigned distance)
{
    static const float narrow[]={0,0,0,0,0,1.50f,5.79f,10.08f,14.37f,32.18f,
        49.99f,67.80f,85.60f,89.86f,94.11f,98.37f};
    static const float wide[]={0,0,0,.73f,2.45f,9.15f,15.86f,22.56f,29.27f,
        39.30f,49.33f,59.36f,69.39f,75.93f,82.47f,89.01f,95.55f,97.21f,98.86f};
    if(model==0)return distance<sizeof(narrow)/sizeof(narrow[0])?narrow[distance]:100.0f;
    if(model==2)return distance<sizeof(wide)/sizeof(wide[0])?wide[distance]:100.0f;
    return route_model_reflection(distance);
}
static inline route_distance_observation_t route_distance_observe_ensemble(float b,float d,bool right_boundary)
{
    route_distance_observation_t o={0};
    if(!isfinite(b)||!isfinite(d)||b<0||b>100||d<0||d>100||
       fabsf(b-d)<25.0f)return o;
    float costs[69],best=1e9f;
    for(int x=-34;x<=34;++x){
        costs[x+34]=1e9f;
        for(unsigned m=0;m<3;++m){
            float e_b=b-route_ensemble_reflection(m,route_distance_abs(x+12));
            float e_d=d-route_ensemble_reflection(m,route_distance_abs(x-12));
            float e=(e_b*e_b+e_d*e_d)*0.5f;
            if(e<costs[x+34])costs[x+34]=e;
            if(e<best)best=e;
        }
    }
    if(best>64.0f)return o;
    int lo=34,hi=-34;
    for(int x=-34;x<=34;++x)if(costs[x+34]<=best+25.0f){
        if(x<lo)lo=x;
        if(x>hi)hi=x;
    }
    float target=right_boundary?-12.0f:12.0f;
    o.lower_mm=lo-.5f;o.upper_mm=hi+.5f;
    o.residual=sqrtf(best);
    o.valid=o.upper_mm-o.lower_mm<=6 && ((target>0&&o.lower_mm>0)||(target<0&&o.upper_mm<0));
    o.near_edge=o.lower_mm>=target-8 && o.upper_mm<=target+8;
    if(o.valid)o.center_mm=(o.lower_mm+o.upper_mm)*.5f;
    return o;
}
#endif
