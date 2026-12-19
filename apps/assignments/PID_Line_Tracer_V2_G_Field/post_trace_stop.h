#ifndef POST_TRACE_STOP_H
#define POST_TRACE_STOP_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Brake at the first qualified red candidate. Keep the candidate's local
 * origin while red is confirmed; require a measured stop before handoff.
 * Wheel travel and yaw are encoder estimates, not externally measured pose. */
typedef enum { POST_STOP_IDLE=0, POST_STOP_BRAKING, POST_STOP_READY, POST_STOP_LIMIT } post_stop_status_t;
typedef struct {
    post_stop_status_t status;
    uint32_t start_us;
    float red_mm, red_heading_deg, drift_mm, delta_heading_deg;
    unsigned red_sensor_mask, stationary_ticks;
} post_trace_stop_t;
static inline void post_trace_stop_begin(post_trace_stop_t *s, uint32_t now,
    float distance_mm, float heading_deg, unsigned mask) {
    *s=(post_trace_stop_t){POST_STOP_BRAKING,now,distance_mm,heading_deg,0,0,mask,0};
}
static inline post_stop_status_t post_trace_stop_update(post_trace_stop_t *s,
    uint32_t now, float distance_mm, float heading_deg, float left_dps, float right_dps,
    bool confirmed, float stationary_max_dps, unsigned stable_ticks,
    float max_drift_mm, uint32_t max_us) {
    if(s->status!=POST_STOP_BRAKING) return s->status;
    if(!isfinite(distance_mm)||!isfinite(heading_deg)||!isfinite(left_dps)||!isfinite(right_dps)||
        !isfinite(s->red_mm)||!isfinite(s->red_heading_deg)) {
        s->status=POST_STOP_LIMIT; return s->status;
    }
    s->drift_mm=distance_mm-s->red_mm;
    s->delta_heading_deg=remainderf(heading_deg-s->red_heading_deg,360.0f);
    if(fabsf(s->drift_mm)>=max_drift_mm || (uint32_t)(now-s->start_us)>=max_us) {
        s->status=POST_STOP_LIMIT; return s->status;
    }
    if(!confirmed || fabsf(left_dps)>stationary_max_dps || fabsf(right_dps)>stationary_max_dps) {
        s->stationary_ticks=0;
    } else if(++s->stationary_ticks>=stable_ticks) {
        s->status=POST_STOP_READY;
    }
    return s->status;
}
#endif
