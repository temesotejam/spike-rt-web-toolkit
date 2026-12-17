#include <assert.h>
#include <math.h>
#include <stdio.h>
#define ROUTE_CORNER_FIRST_REF_MIN_DEG 80.0f
#include "../../apps/assignments/PID_Line_Tracer_V2/route_corner_detector.h"

int main(void)
{
    route_corner_detector_t d;
    route_corner_init(&d,0);
    route_corner_output_t out=route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,77,30,true,false);
    assert(!out.second_90_complete);
    for (int i=0;i<10;i++) {
        out=route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,77,0,true,false);
        assert(!out.second_90_complete);
    }
    assert(d.initial_count==1 && fabsf(d.reference_deg-80.0f)<0.01f);
    /* The observed second straight is 106.5 deg relative to the prematurely
     * accepted 77 deg first corner, but 103.5 deg relative to the bounded
     * reference. Continue to require positive turning and stable line yaw. */
    route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,150,30,true,false);
    route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,-176.5f,30,true,false);
    for (int i=0;i<10;i++)
        assert(!route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,-176.5f,0,false,false).second_90_complete);
    for (int i=0;i<9;i++)
        assert(!route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,-176.5f,0,true,false).second_90_complete);
    assert(route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,-176.5f,0,true,false).second_90_complete);
    assert(d.initial_count==2);
    /* A normally settled first corner retains its actual yaw reference. */
    route_corner_init(&d,0);
    route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,94,30,true,false);
    for (int i=0;i<10;i++) route_corner_update(&d,ROUTE_SEQ_WAIT_SECOND_90,94,0,true,false);
    assert(d.initial_count==1 && fabsf(d.reference_deg-94.0f)<0.01f);
    puts("route corner reference tests passed");
    return 0;
}
