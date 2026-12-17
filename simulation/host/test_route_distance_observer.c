#include "route_distance_observer.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
int main(void){
    route_distance_observation_t a=route_distance_observe(100,0,false);
    assert(!a.valid && a.near_edge && a.lower_mm<=12 && a.upper_mm>=12);
    a=route_distance_observe(100,100,false);assert(!a.valid&&!a.near_edge);
    a=route_distance_observe(0,0,false);assert(!a.valid&&!a.near_edge);
    a=route_distance_observe(NAN,0,false);assert(!a.valid&&!a.near_edge);
    a=route_distance_observe(0,100,false);assert(!a.valid&&!a.near_edge);
    for(int x=-25;x<=25;x++){
        float b=route_model_reflection(route_distance_abs(x+12));
        float d=route_model_reflection(route_distance_abs(x-12));
        a=route_distance_observe(b,d,x<0);
        route_distance_observation_t m=route_distance_observe(d,b,x>=0);
        assert(a.valid==m.valid && a.near_edge==m.near_edge);
        if(a.valid){
            assert(a.lower_mm<=x&&a.upper_mm>=x);
            assert(fabsf(a.center_mm-x)<=3);
            assert(fabsf(a.center_mm+m.center_mm)<0.01f);
        }
        if(a.near_edge)assert(abs(x-(x<0?-12:12))<=8);
    }
    puts("distance observer: synthetic symmetry, ambiguity and valid interval tests passed");
}
