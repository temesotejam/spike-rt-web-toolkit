#include "route_temporal_observer.h"
#include <assert.h>
#include <stdio.h>
/* Exact interval synthetic observations isolate the geometry. */
static route_distance_observation_t interval(float lo,float hi){
    route_distance_observation_t o={0};o.lower_mm=lo;o.upper_mm=hi;return o;
}
int main(void){
    route_temporal_t s={0};route_temporal_result_t r={0};
    /* Stationary ambiguous plateau must not become a point estimate. */
    for(int i=0;i<100;++i)
      r=route_temporal_update(&s,true,interval(6,18),false,0,0,.01f);
    assert(r.tracking&&!r.valid);
    route_temporal_reset(&s);
    /* Motion during a known left yaw shifts the line to robot right. */
    float theta=0,x=8,ds=1;bool found=false;
    for(int i=0;i<75;++i){
        float next=theta+(i<25?.12f:0);
        x+=ds*route_temporal_sin((theta+next)*.5f)+35*(route_temporal_sin(next)-route_temporal_sin(theta));theta=next;
        /* first 35 samples precise; next observations wide but consistent */
        route_distance_observation_t o=i<35?interval(x-.5f,x+.5f):interval(x-4,x+4);
        r=route_temporal_update(&s,true,o,false,i*ds,theta,.01f);
        if(r.tracking){assert(r.lo<=x&&r.hi>=x);if(r.valid&&i>=35)found=true;}
    }
    assert(found);
    r=route_temporal_update(&s,false,interval(6,18),false,76,theta,.01f);
    assert(!s.initialized&&!r.valid);
    r=route_temporal_update(&s,true,interval(-18,-6),true,77,theta,.01f);assert(r.restarted&&!r.valid);
    r=route_temporal_update(&s,true,interval(-18,-6),true,200,theta,.01f);assert(r.restarted&&!r.valid);
    r=route_temporal_update(&s,true,interval(-18,-6),true,201,NAN,.01f);assert(!s.initialized&&!r.valid);
    puts("temporal observer: bounded prediction, ambiguous stationary, reset and invalid-data tests passed");
}
