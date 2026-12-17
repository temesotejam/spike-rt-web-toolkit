#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_heading_fusion.h"

static void near(float actual,float expected)
{
    assert(fabsf(actual-expected)<0.0001f);
}

int main(void)
{
    route_heading_t h;
    route_heading_reset(&h);
    route_heading_update(&h,1,100,100,200,10000,true,1);
    near(h.yaw_deg,1); assert(!h.gyro_used);
    route_heading_update(&h,2,100,102,200,20000,true,0.75f);
    near(h.yaw_deg,2.75f); near(h.rate_dps,175); assert(h.gyro_used);
    /* Repeated/stale gyro: encoder continues, no accumulated delta replay. */
    route_heading_update(&h,3,100,102,200,20000,true,1);
    near(h.yaw_deg,3.75f); assert(!h.gyro_used);
    route_heading_update(&h,4,100,102,200,20000,true,1);
    near(h.yaw_deg,4.75f); assert(!h.gyro_used);
    route_heading_update(&h,5,100,108,200,50000,true,1);
    near(h.yaw_deg,5.75f); assert(!h.gyro_used);
    route_heading_update(&h,6,100,110,200,60000,true,1);
    near(h.yaw_deg,7.75f); assert(h.gyro_used);
    /* Nonfinite or uncalibrated IMU is never used, including rate. */
    route_heading_update(&h,7,100,NAN,NAN,70000,true,1);
    near(h.yaw_deg,8.75f); near(h.rate_dps,100); assert(!h.gyro_used);
    route_heading_update(&h,8,100,120,200,80000,false,1);
    near(h.yaw_deg,9.75f); near(h.rate_dps,100); assert(!h.gyro_used);
    route_heading_update(&h,9,100,122,200,90000,true,1);
    near(h.yaw_deg,10.75f); assert(!h.gyro_used);
    /* Encoder wrap and microsecond timestamp wrap. */
    route_heading_reset(&h);
    h.last_encoder_deg=179; h.last_gyro_deg=200;
    h.last_gyro_us=UINT32_MAX-4999U; h.last_gyro_valid=true;
    route_heading_update(&h,-179,200,203,300,5000,true,0.5f);
    near(h.yaw_deg,2.5f); near(h.rate_dps,250); assert(h.gyro_used);
    /* Timestamp gap with fresh sample: rebase only. */
    route_heading_update(&h,-177,200,213,300,55000,true,1);
    near(h.yaw_deg,4.5f); assert(!h.gyro_used);
    route_heading_update(&h,-176,100,215,200,65000,true,1);
    near(h.yaw_deg,6.5f); assert(h.gyro_used);
    /* Sudden angle jump or impossible angular velocity cannot cause a jump. */
    route_heading_update(&h,-175,100,300,100,75000,true,1);
    near(h.yaw_deg,7.5f); assert(!h.gyro_used);
    route_heading_update(&h,-174,100,301,900,85000,true,1);
    near(h.yaw_deg,8.5f); assert(!h.gyro_used);
    route_heading_update(&h,-173,100,218,100,95000,true,1);
    near(h.yaw_deg,9.5f); assert(!h.gyro_used);
    route_heading_update(&h,-172,100,219,100,105000,true,1);
    near(h.yaw_deg,10.5f); assert(h.gyro_used);
    route_heading_reset(&h); near(h.yaw_deg,0); assert(!h.gyro_used);
    puts("Route heading fusion tests PASS (calibration gate, wrap, stale/repeated sample, reacquire)");
    return 0;
}
