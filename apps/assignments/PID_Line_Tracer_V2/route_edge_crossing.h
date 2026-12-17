#ifndef ROUTE_EDGE_CROSSING_H
#define ROUTE_EDGE_CROSSING_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#ifndef ROUTE_CROSS_GAP_US
#define ROUTE_CROSS_GAP_US 0U
#endif
typedef enum { EDGE_IDLE, EDGE_CROSSING, EDGE_ACQUIRED, EDGE_FAILED } edge_cross_status_t;
typedef struct {edge_cross_status_t status; bool target_right; uint32_t start_us; float start_mm; unsigned stable; uint32_t gap_start_us; bool in_gap;} edge_crossing_t;
static inline void edge_cross_start(edge_crossing_t *c,bool target_right,uint32_t now,float distance_mm){
 *c=(edge_crossing_t){EDGE_CROSSING,target_right,now,distance_mm,0,0,false};
}
/* Positive steering turns right. Moving to the right edge requires rightward motion.
 * Caller retains line feedback and recovery; this is only a bounded assist. */
static inline float edge_cross_update_gap(edge_crossing_t *c,uint32_t now,float distance_mm,float b,float d,bool line_visible,uint32_t timeout_us,float max_mm,float bias_dps,uint32_t gap_us){
 if(c->status!=EDGE_CROSSING)return 0;
 if(!isfinite(b)||!isfinite(d)||!isfinite(distance_mm)||!isfinite(c->start_mm)||!isfinite(bias_dps)||!isfinite(max_mm)||(uint32_t)(now-c->start_us)>=timeout_us||fabsf(distance_mm-c->start_mm)>=max_mm){c->status=EDGE_FAILED;return 0;}
 if (!line_visible) {
    c->stable=0;
    if (!c->in_gap) { c->in_gap=true; c->gap_start_us=now; }
    /* Release the crossing assist while the line is unobservable.
     * The caller's ordinary line-loss logic remains active, and the
     * original total crossing time/travel limits are never restarted. */
    if ((uint32_t)(now-c->gap_start_us)>=gap_us)
        c->status=EDGE_FAILED;
    return 0;
 }
 c->in_gap=false;
 bool matched=c->target_right?(b<=45&&d>=70):(d<=45&&b>=70);
 if(matched){if(++c->stable>=3)c->status=EDGE_ACQUIRED;return 0;}
 c->stable=0;
 float contrast=c->target_right?d-b:b-d;
 float scale=fmaxf(0.2f,fminf(1.0f,(100.0f-contrast)/100.0f));
 return (c->target_right?1.0f:-1.0f)*fabsf(bias_dps)*scale;
}
/* Compatibility wrapper for the ordinary fixed-gap caller and tests. */
static inline float edge_cross_update(edge_crossing_t *c,uint32_t now,float distance_mm,float b,float d,bool line_visible,uint32_t timeout_us,float max_mm,float bias_dps){
 return edge_cross_update_gap(c,now,distance_mm,b,d,line_visible,timeout_us,max_mm,bias_dps,ROUTE_CROSS_GAP_US);
}
#endif
