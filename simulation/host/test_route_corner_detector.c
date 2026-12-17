#include <assert.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_corner_detector.h"
static route_corner_output_t step(route_corner_detector_t *d, route_edge_sequence_state_t s,float y,float r,bool visible,bool recovery){
 return route_corner_update(d,s,y,r,visible,recovery);
}
static route_corner_output_t settle(route_corner_detector_t *d,route_edge_sequence_state_t s,float y){
 route_corner_output_t o={0};
 for(int i=0;i<10;i++){o=step(d,s,y,0,true,false);if(i<9)assert(!o.second_90_complete&&!o.final_90_complete);}
 return o;
}
int main(void){
 route_corner_detector_t d; route_corner_init(&d,0);
 step(&d,ROUTE_SEQ_WAIT_SECOND_90,30,40,true,false);
 assert(!settle(&d,ROUTE_SEQ_WAIT_SECOND_90,60).second_90_complete);
 assert(!settle(&d,ROUTE_SEQ_WAIT_SECOND_90,90).second_90_complete);
 assert(d.initial_count==1);
 step(&d,ROUTE_SEQ_WAIT_SECOND_90,120,40,true,false);
 for(int i=0;i<20;i++)assert(!step(&d,ROUTE_SEQ_WAIT_SECOND_90,180,0,false,false).second_90_complete);
 assert(settle(&d,ROUTE_SEQ_WAIT_SECOND_90,180).second_90_complete);
 assert(!step(&d,ROUTE_SEQ_WAIT_SECOND_90,180,0,true,false).second_90_complete);
 for(int i=0;i<20;i++)assert(!step(&d,ROUTE_SEQ_WAIT_SECOND_BLUE,270,0,true,false).final_90_complete);
 step(&d,ROUTE_SEQ_WAIT_FINAL_90,450,0,true,false);
 step(&d,ROUTE_SEQ_WAIT_FINAL_90,480,40,true,false);
 for(int i=0;i<20;i++)assert(!step(&d,ROUTE_SEQ_WAIT_FINAL_90,540,0,true,true).final_90_complete);
 assert(settle(&d,ROUTE_SEQ_WAIT_FINAL_90,540).final_90_complete);
 assert(!step(&d,ROUTE_SEQ_WAIT_FINAL_90,540,0,true,false).final_90_complete);
 puts("corner detector synthetic tests PASS");return 0;
}
