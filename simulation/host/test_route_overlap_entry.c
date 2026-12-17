#include <assert.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_overlap_entry.h"

static bool tick(route_overlap_entry_t *a, uint32_t us, float mm, float l, float r,
                 bool visible, bool recovering, bool waiting)
{
    return route_overlap_entry_update(a, true, false, waiting, visible, recovering,
        us, mm, 0.0f, 5.0f, -10.0f, l, r);
}
static void start(route_overlap_entry_t *a, uint32_t t, float mm)
{
    route_overlap_entry_reset(a);
    for (unsigned i=0; i<15; ++i) assert(!tick(a,t-150000U+i*10000U,mm,0,0,true,false,true));
    assert(tick(a,t,mm,0,0,true,false,true));
    assert(a->started && a->active && a->start_us==t && a->start_mm==mm);
}
int main(void)
{
    route_overlap_entry_t a = {0};
    for (unsigned i=0;i<15;++i) assert(!tick(&a,i*10000U,100,0,0,true,false,true));
    assert(!tick(&a,150000,100,13,0,true,false,true));
    assert(a.dark_ticks==0 && !a.started);
    for(unsigned i=0;i<20;++i) assert(!tick(&a,i*10000U,361,0,0,true,false,true));
    assert(!a.started);
    assert(!route_overlap_entry_update(&a,true,false,true,true,false,0,100,0,-46,-10,0,0));
    assert(!route_overlap_entry_update(&a,true,false,true,true,false,0,100,0,0,-20,0,0));
    assert(!route_overlap_entry_update(&a,true,true,true,true,false,0,100,0,5,-10,0,0));
    start(&a,200000,100);
    assert(tick(&a,849999,144.9,45,45,true,false,true));
    assert(!tick(&a,850000,144.9,45,45,true,false,true));
    for(unsigned i=0;i<40;++i) assert(!tick(&a,860000+i*10000U,144.9,0,0,true,false,true));
    assert(a.started && !a.active);
    start(&a,200000,100); assert(!tick(&a,210000,145,0,0,true,false,true));
    start(&a,200000,100); assert(!tick(&a,210000,100,0,0,false,false,true));
    start(&a,200000,100); assert(!tick(&a,210000,100,0,0,true,true,true));
    start(&a,200000,100); assert(!tick(&a,210000,100,0,0,true,false,false));
    start(&a,200000,100); assert(!tick(&a,210000,100,70,45,true,false,true));
    start(&a,UINT32_MAX-100000U,100); assert(tick(&a,100000,105,0,0,true,false,true));
    assert(!tick(&a,550000,105,0,0,true,false,true));
    puts("Route overlap entry tests passed");
    return 0;
}
