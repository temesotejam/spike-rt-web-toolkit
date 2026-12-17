#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_crossing.h"
#include "../../apps/assignments/PID_Line_Tracer_V2/route_cross_reacquire.h"

int main(void)
{
    assert(route_cross_gap_for_state(ROUTE_SEQ_WAIT_T2,100,300,200)==100);
    assert(route_cross_gap_for_state(ROUTE_SEQ_WAIT_FIRST_BLUE,100,300,200)==300);
    assert(route_cross_gap_for_state(ROUTE_SEQ_DONE,100,300,200)==200);
    assert(route_cross_gap_for_state(ROUTE_SEQ_WAIT_T7,100,300,200)==100);
    assert(route_partial_continue(true,59999,0,60000));
    assert(!route_partial_continue(true,60000,0,60000));
    assert(!route_partial_continue(false,10000,0,60000));
    assert(!route_partial_continue(true,0,0,0));
    assert(route_partial_continue(true,10000,UINT32_MAX-10000,60000));

    edge_crossing_t c;
    edge_cross_start(&c,true,0,0);
    assert(edge_cross_update_gap(&c,10000,1,0,100,true,1500000,100,35,300000)==0);
    assert(c.stable==1);
    assert(edge_cross_update_gap(&c,20000,2,100,100,false,1500000,100,35,300000)==0);
    assert(c.stable==0 && c.status==EDGE_CROSSING);
    assert(edge_cross_update_gap(&c,319999,15,100,100,false,1500000,100,35,300000)==0);
    assert(c.status==EDGE_CROSSING);
    assert(edge_cross_update_gap(&c,320000,16,100,100,false,1500000,100,35,300000)==0);
    assert(c.status==EDGE_FAILED);
    edge_cross_start(&c,true,0,0);
    assert(edge_cross_update_gap(&c,1499999,25,100,100,false,1500000,100,35,300000)==0);
    assert(c.status==EDGE_CROSSING);
    assert(edge_cross_update_gap(&c,1500000,25,100,100,false,1500000,100,35,300000)==0);
    assert(c.status==EDGE_FAILED);
    edge_cross_start(&c,true,0,0);
    assert(edge_cross_update_gap(&c,10000,100,100,100,false,1500000,100,35,300000)==0);
    assert(c.status==EDGE_FAILED);
    puts("route crossing reacquisition / pulse tests passed");
    return 0;
}
