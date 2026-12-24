#include <assert.h>
#include <math.h>
#include "feature_anchor_v8.h"
static void sample(feature_anchor_v8_t *a,yaw_observer_v8_t *o,unsigned zone,
                   float e,float g,float mm,float sign) {
    for(int i=0;i<95;i++)fa8_straight(a,o,zone,true,e,g,mm+i*.8f,.01f,sign);
}
int main(void){
    feature_anchor_v8_t a;yaw_observer_v8_t o;fa8_reset(&a);y8_reset(&o);
    /* Never skip anchors or re-accept a duplicate. */
    assert(!fa8_blue(&a,2,100));assert(fa8_blue(&a,1,200));assert(!fa8_blue(&a,1,250));
    assert(fa8_blue(&a,2,300));assert(fa8_blue(&a,3,400));
    for(int i=0;i<4;i++)assert(!fa8_final_blue(&a,true,true,false,500+i,.01f));
    for(int i=0;i<20;i++)assert(!fa8_final_blue(&a,true,false,true,505+i,.01f));
    assert(!a.final_seen);
    for(int i=0;i<20;i++)fa8_final_blue(&a,true,true,false,600+i,.01f);
    for(int i=0;i<20;i++)fa8_final_blue(&a,true,false,true,620+i,.01f);
    assert(a.final_seen&&a.blue_mask==15&&a.last_blue_mm==619);
    /* Interrupted straight cannot become a valid reference. */
    for(int i=0;i<40;i++)fa8_straight(&a,&o,1,true,0,0,300+i,.01f,1);
    fa8_straight(&a,&o,1,false,0,0,340,.01f,1);
    for(int i=0;i<40;i++)fa8_straight(&a,&o,1,true,0,0,350+i,.01f,1);
    assert(a.completed==0);
    fa8_straight(&a,&o,1,false,0,0,400,.01f,1);
    sample(&a,&o,1,179,179,450,1);
    assert(a.completed==1);
    for(int i=0;i<1000;i++)fa8_straight(&a,&o,0,false,0,0,900,.01f,1);
    sample(&a,&o,2,-87,-98,1500,1);
    assert(a.completed==2&&o.e_per_mm_target>0&&o.g_target<0);
    assert(fabsf(o.e_per_mm_target)<=.00501f&&fabsf(o.g_target)<=.5501f);
    assert(o.e_off==0&&o.g_off==0);
    /* Adjust future increments only. Source gap cannot insert missing motion. */
    y8_update(&o,0,0,1500,.01f,true,false,false);
    y8_update(&o,0,0,1501,.01f,true,false,false);
    assert(fabsf(o.g_off)<.01f&&fabsf(o.e_off)<.01f);
    float prev=o.g_off;
    y8_update(&o,0,99,1600,.01f,false,false,false);
    assert(o.g_off==prev);
    return 0;
}
