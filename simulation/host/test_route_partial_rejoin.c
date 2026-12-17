#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_partial_rejoin.h"

int main(void)
{
    assert(route_partial_rejoin_phase(true,false,false,false,true));
    assert(route_partial_rejoin_phase(false,true,true,true,false));
    assert(!route_partial_rejoin_phase(false,false,true,true,false));
    assert(!route_partial_rejoin_phase(false,true,false,true,false));
    assert(!route_partial_rejoin_phase(false,true,true,false,false));
    assert(!route_partial_rejoin_phase(false,true,true,true,true));
    assert(route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,1,1,100,60));
    assert(route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,-1,-1,55,100));
    assert(!route_partial_rejoin_ready(false,true,1000000,0,true,true,3,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,false,1000000,0,true,true,3,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,true,999999,0,true,true,3,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,false,true,3,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,false,3,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,2,3,1,1,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,1,-1,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,0,0,100,60));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,1,1,100,61));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,1,1,100,100));
    assert(!route_partial_rejoin_ready(true,true,1000000,0,true,true,3,3,1,1,NAN,60));
    assert(route_partial_rejoin_ready(true,true,500000,UINT32_MAX-499999U,true,true,3,3,1,1,100,60));
    puts("route partial rejoin tests passed");
    return 0;
}
