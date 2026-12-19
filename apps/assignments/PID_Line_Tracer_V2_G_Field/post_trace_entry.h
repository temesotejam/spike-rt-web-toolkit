#ifndef POST_TRACE_ENTRY_H
#define POST_TRACE_ENTRY_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
typedef enum {POST_ENTRY_WAIT_LINE=0, POST_ENTRY_ARMED, POST_ENTRY_BAD_START, POST_ENTRY_LIMIT} post_entry_status_t;
typedef struct {
    post_entry_status_t status;
    unsigned line_ticks, early_red_ticks;
    uint32_t started_us;
    float started_mm;
} post_trace_entry_t;
static inline void post_trace_entry_reset(post_trace_entry_t *e, uint32_t now, float mm) {
    *e=(post_trace_entry_t){POST_ENTRY_WAIT_LINE,0U,0U,now,mm};
}
/* R: B dark/D white; L: D dark/B white. */
static inline bool post_trace_entry_edge(bool right_course, float b, float d) {
    return right_course ? (b<=45.0f && d>=70.0f) : (d<=45.0f && b>=70.0f);
}
/* Before the real red marker can be accepted, obtain actual edge evidence.
 * Limits use distance relative to launch and unsigned wrap-safe time. */
static inline post_entry_status_t post_trace_entry_update(post_trace_entry_t *e,
    uint32_t now, float mm, bool expected_edge, bool red,
    unsigned confirm_ticks, float max_mm, uint32_t max_us) {
    if(e->status==POST_ENTRY_BAD_START || e->status==POST_ENTRY_LIMIT) return e->status;
    if(!isfinite(mm) || !isfinite(e->started_mm) ||
       fabsf(mm-e->started_mm)>=max_mm || (uint32_t)(now-e->started_us)>=max_us) {
        e->status=POST_ENTRY_LIMIT; return e->status;
    }
    if(e->status==POST_ENTRY_ARMED) return e->status;
    if(red) {
        e->line_ticks=0U;
        if(++e->early_red_ticks>=confirm_ticks) e->status=POST_ENTRY_BAD_START;
    } else {
        e->early_red_ticks=0U;
        if(!expected_edge) e->line_ticks=0U;
        else if(++e->line_ticks>=confirm_ticks) e->status=POST_ENTRY_ARMED;
    }
    return e->status;
}
#endif
