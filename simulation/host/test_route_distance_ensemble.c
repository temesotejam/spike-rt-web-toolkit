#include "route_distance_observer_ensemble.h"
#include <assert.h>
#include <stdio.h>
int main(void){
    unsigned valid=0,near=0;
    route_distance_observation_t a=route_distance_observe_ensemble(100,0,false);
    assert(!a.valid && a.near_edge && a.lower_mm<=12 && a.upper_mm>=12);
    a=route_distance_observe_ensemble(100,100,false);assert(!a.valid&&!a.near_edge);
    a=route_distance_observe_ensemble(NAN,0,false);assert(!a.valid&&!a.near_edge);
    for(unsigned m=0;m<3;++m)for(int x=-34;x<=34;++x){
        float b=route_ensemble_reflection(m,route_distance_abs(x+12));
        float d=route_ensemble_reflection(m,route_distance_abs(x-12));
        a=route_distance_observe_ensemble(b,d,x<0);
        route_distance_observation_t rev=route_distance_observe_ensemble(d,b,x>=0);
        assert(a.valid==rev.valid&&a.near_edge==rev.near_edge);
        if(a.valid){++valid;assert(a.lower_mm<=x&&a.upper_mm>=x);assert(fabsf(a.center_mm+rev.center_mm)<0.01f);}
        if(a.near_edge){++near;assert(fabsf(x-(x<0?-12.0f:12.0f))<=8);}
    }
    assert(valid>0&&near>0);
    printf("ensemble: %u valid, %u near, all exact samples consistent\n",valid,near);
}
