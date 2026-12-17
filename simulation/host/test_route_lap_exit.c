#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_lap_exit.h"
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_sequence.h"

static route_lap_exit_output_t update(route_lap_exit_t *e,uint32_t t,float d,float yaw,bool blue)
{
    return route_lap_exit_update(e,t,d,yaw,blue,295,100,1000,80);
}

int main(void)
{
    route_lap_exit_t e;
    route_lap_exit_reset(&e);
    assert(!update(&e,0,0,-300,false).ready);
    assert(!update(&e,10,0,-279,true).ready);
    assert(!update(&e,100,10,-300,false).ready);
    assert(!update(&e,110,10,-294,false).ready);
    assert(update(&e,110,10,-295,false).ready);
    /* A fresh fragment resets elapsed-clear time. */
    assert(!update(&e,111,10,-296,true).ready);
    assert(!update(&e,210,10,-300,false).ready);
    assert(update(&e,211,10,-300,false).ready);
    assert(update(&e,1111,10,-300,false).expired);
    assert(!e.blue_seen);
    assert(!update(&e,1120,10,-300,false).ready);
    update(&e,1200,10,-300,true);
    assert(update(&e,1300,90,-300,false).expired);
    update(&e,1301,10,-300,true);
    assert(update(&e,1302,10,NAN,false).expired);
    update(&e,UINT32_MAX-49U,0,-300,true);
    assert(update(&e,50,1,-300,false).ready);
    route_edge_sequence_t s;
    route_edge_sequence_init(&s,100,100,100);
    s.state = ROUTE_SEQ_WAIT_SECOND_BLUE;
    s.t5_exit_ready = false;
    for(uint32_t i=0;i<3;i++)
        assert(!route_edge_sequence_update(&s,i,false,false,true,false,false,false).edge_changed);
    assert(s.state == ROUTE_SEQ_SECOND_BLUE_ACTIVE);
    for(uint32_t i=3;i<6;i++)
        assert(!route_edge_sequence_update(&s,i,false,false,false,false,true,false).edge_changed);
    route_edge_sequence_expire_exit_blue(&s);
    assert(s.state==ROUTE_SEQ_WAIT_SECOND_BLUE && !s.t5_exit_ready && s.black_ticks==0 && s.blue_ticks==0);
    for(uint32_t i=6;i<9;i++)
        assert(!route_edge_sequence_update(&s,i,false,false,true,false,false,false).edge_changed);
    s.t5_exit_ready=true;
    assert(!route_edge_sequence_update(&s,9,false,false,false,false,false,false).edge_changed);
    for(uint32_t i=10;i<12;i++)
        assert(!route_edge_sequence_update(&s,i,false,false,false,false,true,false).edge_changed);
    assert(route_edge_sequence_update(&s,12,false,false,false,false,true,false).event_number==5);
    route_edge_sequence_init(&s,100,100,100);
    assert(s.t5_exit_ready);
    puts("Route lap exit qualification tests passed");
    return 0;
}
