#include <assert.h>
#include <stdio.h>
#include "post_trace_entry.h"
#include "route_field_feedback.h"
#include "post_trace_stop.h"
#define UP(e,t,d,line,red) post_trace_entry_update(&(e),(t),(d),(line),(red),3U,2000.0f,25000000U)
static void run_course(bool right) {
    post_trace_entry_t e={0}; field_goal_t g={0};
    post_trace_entry_reset(&e,1000U,0);
    bool match=post_trace_entry_edge(right,right?20.0f:88.0f,right?88.0f:20.0f);
    assert(match && !post_trace_entry_edge(!right,right?20.0f:88.0f,right?88.0f:20.0f));
    assert(UP(e,11000U,1,match,false)==POST_ENTRY_WAIT_LINE);
    assert(UP(e,21000U,2,false,false)==POST_ENTRY_WAIT_LINE);
    for(unsigned i=0;i<3;i++) UP(e,31000U+i*10000U,3+i,match,false);
    assert(e.status==POST_ENTRY_ARMED);
    assert(field_goal_update(&g,true,false,61000U,10,3,25,900000U)==FIELD_GOAL_WAIT);
    for(unsigned i=0;i<2;i++) assert(field_goal_update(&g,true,true,71000U+10000U*i,200,3,25,900000U)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&g,true,false,91000U,200,3,25,900000U)==FIELD_GOAL_WAIT);
    for(unsigned i=0;i<2;i++) assert(field_goal_update(&g,true,true,101000U+10000U*i,201,3,25,900000U)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&g,true,true,121000U,203,3,25,900000U)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&g,false,false,201000U,227.9f,3,25,900000U)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&g,false,false,211000U,228,3,25,900000U)==FIELD_GOAL_REACHED);
    assert(field_goal_update(&g,false,false,221000U,230,3,25,900000U)==FIELD_GOAL_REACHED);
}
static void immediate_brake(void) {
    field_goal_t g={0};
    post_trace_stop_t s={0};
    post_trace_stop_begin(&s,10000U,100.0f,179.0f,1U);
    for(unsigned i=0;i<2;i++) {
        assert(field_goal_update(&g,true,true,10000U+i*10000U,100+i,3,0,900000U)==FIELD_GOAL_WAIT);
        assert(post_trace_stop_update(&s,10000U+i*10000U,100+i,179,100,100,false,8,5,120,1500000U)==POST_STOP_BRAKING);
    }
    assert(field_goal_update(&g,true,true,30000U,104,3,0,900000U)==FIELD_GOAL_REACHED);
    assert(field_goal_update(&g,true,false,40000U,105,3,0,900000U)==FIELD_GOAL_REACHED);
    assert(post_trace_stop_update(&s,30000U,104,-179,20,20,true,8,5,120,1500000U)==POST_STOP_BRAKING);
    assert(post_trace_stop_update(&s,40000U,105,-179,0,0,true,8,5,120,1500000U)==POST_STOP_BRAKING);
    assert(post_trace_stop_update(&s,50000U,105,-179,0,9,true,8,5,120,1500000U)==POST_STOP_BRAKING);
    for(unsigned i=0;i<4;i++) assert(post_trace_stop_update(&s,60000U+10000U*i,105,-179,0,0,true,8,5,120,1500000U)==POST_STOP_BRAKING);
    assert(post_trace_stop_update(&s,100000U,105,-179,0,0,true,8,5,120,1500000U)==POST_STOP_READY);
    assert(s.drift_mm==5 && s.delta_heading_deg==2 && s.red_sensor_mask==1);
    post_trace_stop_begin(&s,0,100,0,2);
    assert(post_trace_stop_update(&s,1500000U,101,0,0,0,true,8,5,120,1500000U)==POST_STOP_LIMIT);
    post_trace_stop_begin(&s,0,100,0,2);
    assert(post_trace_stop_update(&s,10000U,220,0,0,0,true,8,5,120,1500000U)==POST_STOP_LIMIT);
    post_trace_stop_begin(&s,0,100,0,2);
    assert(post_trace_stop_update(&s,10000U,NAN,0,0,0,true,8,5,120,1500000U)==POST_STOP_LIMIT);
}
int main(void) {
    immediate_brake();
    run_course(true);run_course(false);
    post_trace_entry_t e={0};
    post_trace_entry_reset(&e,0,0);
    for(int i=0;i<2;i++) assert(UP(e,10000U*i,0,true,true)==POST_ENTRY_WAIT_LINE);
    assert(UP(e,20000U,0,true,true)==POST_ENTRY_BAD_START);
    assert(UP(e,30000U,0,true,false)==POST_ENTRY_BAD_START);
    post_trace_entry_reset(&e,0,0);
    assert(UP(e,25000000U,0,false,false)==POST_ENTRY_LIMIT);
    post_trace_entry_reset(&e,0,0);
    assert(UP(e,10000U,2000.0f,false,false)==POST_ENTRY_LIMIT);
    post_trace_entry_reset(&e,0,0);
    assert(UP(e,10000U,NAN,false,false)==POST_ENTRY_LIMIT);
    post_trace_entry_reset(&e,UINT32_MAX-10000U,0);
    assert(UP(e,9999U,5,true,false)==POST_ENTRY_WAIT_LINE);
    field_goal_t g={0};
    for(int i=0;i<3;i++) field_goal_update(&g,true,true,10000U*i,200,3,25,900000U);
    assert(field_goal_update(&g,true,true,920000U,210,3,25,900000U)==FIELD_GOAL_TIMEOUT);
    puts("post-trace tests: PASS (L/R, legacy advance, zero advance, red qualification, brake settle/drift/timeout, bad start)");
}
