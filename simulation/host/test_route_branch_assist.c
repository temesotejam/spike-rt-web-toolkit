#include <assert.h>
#include <math.h>
#include <stdio.h>
#define ROUTE_T2_COLOR_ANCHOR 1
#include "../../apps/assignments/PID_Line_Tracer_V2/route_branch_assist.h"
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_sequence.h"
static void near(float a,float b){assert(fabsf(a-b)<1e-4f);}
static float bias(route_branch_assist_t *a,bool window,bool wait,bool b,bool k,
                  bool onblue,bool visible,bool recovery,float yaw){
    return route_branch_assist_bias(a,window,wait,b,k,onblue,visible,recovery,yaw,10,5,40);
}
int main(void){
    route_branch_assist_t a;
    route_branch_assist_reset(&a);
    assert(!route_branch_assist_window(&a,true,100,0,10,0,200,100,0));
    assert(route_branch_assist_ready(&a,false,0,10));
    route_branch_assist_reference(&a,179);
    assert(route_branch_assist_window(&a,true,100,0,10,0,200,100,-179));
    near(route_branch_assist_error(&a,-179,10),8);
    near(bias(&a,true,true,true,false,true,true,false,-179),-40);
    near(bias(&a,true,true,true,false,true,true,false,-171),0);
    near(bias(&a,true,true,true,false,false,true,false,-179),0);
    near(bias(&a,true,true,false,true,true,true,false,-179),0);
    near(bias(&a,true,false,true,true,true,true,false,-179),0);
    near(bias(&a,true,true,true,true,true,false,false,-179),0);
    near(bias(&a,true,true,true,true,true,true,true,-179),0);
    near(bias(&a,false,true,true,true,true,true,false,-179),0);
    assert(!route_branch_assist_window(&a,true,200,0,0,0,200,100,0));
    assert(!route_branch_assist_window(&a,true,199,0,100,0,200,100,0));
    assert(!route_branch_assist_window(&a,true,199,0,-100,0,200,100,0));
    assert(!route_branch_assist_window(&a,true,20,0,NAN,0,200,100,0));
    assert(route_branch_assist_window(&a,true,10,UINT32_MAX-9,0,0,21,100,0));
    assert(!route_branch_assist_window(&a,true,10,UINT32_MAX-9,0,0,20,100,0));

    route_late_branch_t late;
    route_late_branch_reset(&late);
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,false,40,25,0,100,5));
    route_branch_assist_reference(&late.reference,179);
    assert(!route_late_branch_try_start(&late,true,true,true,true,true,false,40,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,false,true,true,false,40,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,false,true,false,40,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,true,false,false,40,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,true,40,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,false,46,25,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,false,40,31,-179,100,5));
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,false,40,25,-163,100,5));
    assert(route_late_branch_try_start(&late,true,false,true,true,true,false,45,30,-179,100,5));
    assert(route_late_branch_window(&late,599999,44,-179));
    assert(!route_late_branch_window(&late,600100,44,-179));
    assert(!route_late_branch_window(&late,200,45,-179));
    assert(!route_late_branch_try_start(&late,true,false,true,true,true,false,40,25,-179,600100,44));
    assert(late.start_us==100 && late.start_mm==5);
    route_late_branch_reset(&late);
    assert(!late.started && !late.reference.reference_valid);

    route_edge_sequence_t seq;
    route_edge_sequence_init(&seq,100,100,100);
    assert(seq.t2_heading_ready);
    assert(route_edge_sequence_update(&seq,1,true,false,false,false,true,false).event_number==1);
    seq.t2_heading_ready=false;
    for(uint32_t t=2;t<5;t++) assert(!route_edge_sequence_update(&seq,t,false,false,true,false,false,false).edge_changed);
    for(uint32_t t=5;t<8;t++) assert(!route_edge_sequence_update(&seq,t,false,false,false,false,true,false).edge_changed);
    assert(seq.t2_black_seen);
    assert(!route_edge_sequence_update(&seq,200,false,false,false,false,true,false).edge_changed);
    seq.t2_heading_ready=route_branch_assist_ready(&a,true,-171,10);
    assert(seq.t2_heading_ready);
    /* Even after the angle gate opens, blue/white cannot cause event 2. */
    assert(!route_edge_sequence_update(&seq,201,false,false,true,false,true,false).edge_changed);
    assert(!route_edge_sequence_update(&seq,202,false,false,false,false,false,false).edge_changed);
    assert(route_edge_sequence_update(&seq,203,false,false,false,false,true,false).event_number==2);
    route_edge_sequence_init(&seq,100,100,100);
    route_branch_assist_reset(&a);
    assert(seq.t2_heading_ready && !a.reference_valid);
    puts("Route branch assistance tests passed");
    return 0;
}
