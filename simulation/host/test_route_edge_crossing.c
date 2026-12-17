#include <assert.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_crossing.h"
int main(void){
 edge_crossing_t c;
 for(int right=0;right<2;right++){
 edge_cross_start(&c,right,0,0);
 float b=right?100:0,d=right?0:100;
 float u=edge_cross_update(&c,10000,1,b,d,true,500000,50,30);
 assert(right?u>0:u<0);
 b=right?0:100;d=right?100:0;
 for(int i=0;i<3;i++)assert(edge_cross_update(&c,20000+i*10000,2,b,d,true,500000,50,30)==0);
 assert(c.status==EDGE_ACQUIRED);
 }
 edge_cross_start(&c,true,0,0);
#if ROUTE_CROSS_GAP_US > 0
 /* A short gap resets edge confirmation and releases assist; only three
  * fresh matched observations may acquire the target after reacquisition. */
 assert(edge_cross_update(&c,10000,1,0,100,true,500000,50,30)==0);
 assert(edge_cross_update(&c,20000,2,100,100,false,500000,50,30)==0&&c.status==EDGE_CROSSING);
 assert(c.stable==0);
 assert(edge_cross_update(&c,30000,3,0,100,true,500000,50,30)==0&&c.status==EDGE_CROSSING);
 assert(edge_cross_update(&c,40000,4,0,100,true,500000,50,30)==0&&c.status==EDGE_CROSSING);
 assert(edge_cross_update(&c,50000,5,0,100,true,500000,50,30)==0&&c.status==EDGE_ACQUIRED);
 edge_cross_start(&c,true,UINT32_MAX-20000U,0);
 assert(edge_cross_update(&c,UINT32_MAX-10000U,1,100,100,false,500000,50,30)==0&&c.status==EDGE_CROSSING);
 assert(edge_cross_update(&c,ROUTE_CROSS_GAP_US-10001U,2,100,100,false,500000,50,30)==0&&c.status==EDGE_FAILED);
 /* The original limits apply even during the gap. */
 edge_cross_start(&c,true,0,0);
 assert(edge_cross_update(&c,10000,1,100,100,false,500000,50,30)==0&&c.status==EDGE_CROSSING);
 assert(edge_cross_update(&c,20000,50,100,100,false,500000,50,30)==0&&c.status==EDGE_FAILED);
#else
 assert(edge_cross_update(&c,10000,1,100,100,false,500000,50,30)==0&&c.status==EDGE_FAILED);
#endif
 edge_cross_start(&c,true,0,0);
 assert(edge_cross_update(&c,500000,1,0,0,true,500000,50,30)==0&&c.status==EDGE_FAILED);
 edge_cross_start(&c,true,0,0);
 assert(edge_cross_update(&c,10000,50,0,0,true,500000,50,30)==0&&c.status==EDGE_FAILED);
 puts("edge crossing tests PASS");return 0;
}
