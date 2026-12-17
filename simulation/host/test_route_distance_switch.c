#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_distance_switch.h"
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_sequence.h"
int main(void)
{
    route_distance_switch_t d;
    route_distance_switch_reset(&d);
    assert(route_distance_switch_update(&d,0,0,220,8000000)==ROUTE_DISTANCE_FAILED);
    route_distance_switch_start(&d,UINT32_MAX-999U,1000);
    assert(route_distance_switch_update(&d,1000,950,220,8000000)==ROUTE_DISTANCE_WAIT);
    assert(route_distance_switch_update(&d,1000,1219,220,8000000)==ROUTE_DISTANCE_WAIT);
    assert(route_distance_switch_update(&d,1000,1220,220,8000000)==ROUTE_DISTANCE_READY);
    assert(route_distance_switch_update(&d,7999000,1220,220,8000000)==ROUTE_DISTANCE_FAILED);
    assert(route_distance_switch_update(&d,1000,NAN,220,8000000)==ROUTE_DISTANCE_FAILED);
    assert(route_distance_switch_update(&d,1000,1220,0,8000000)==ROUTE_DISTANCE_FAILED);
    route_distance_switch_start(&d,1000,1220);
    assert(route_distance_switch_update(&d,2000,1220,240,8000000)==ROUTE_DISTANCE_WAIT);
    assert(route_distance_switch_update(&d,2000,1460,240,8000000)==ROUTE_DISTANCE_READY);
    route_edge_sequence_t s;
    route_edge_sequence_init(&s,300000,3000000,2500000);
    s.distance_switch_enabled=true;
    s.state=ROUTE_SEQ_WAIT_T6;
    assert(!route_edge_sequence_update(&s,4000000,false,false,false,false,true,false).edge_changed);
    s.distance_switch_ready=true;
    assert(route_edge_sequence_update(&s,4000001,false,false,false,false,true,false).event_number==6);
    assert(!s.distance_switch_ready);
    assert(!route_edge_sequence_update(&s,9000000,false,false,false,false,true,false).edge_changed);
    s.distance_switch_ready=true;
    assert(route_edge_sequence_update(&s,9000001,false,false,false,false,true,false).event_number==7);
    puts("route distance switch tests passed");
    return 0;
}
