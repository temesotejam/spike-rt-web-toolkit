#ifndef ROUTE_CORNER_DETECTOR_H
#define ROUTE_CORNER_DETECTOR_H
#include <stdbool.h>
#include <math.h>
#include <stdint.h>
#include "route_edge_sequence.h"
#ifndef ROUTE_CORNER_1_TRIGGER_DEG
#define ROUTE_CORNER_1_TRIGGER_DEG 90.0f
#endif
#ifndef ROUTE_CORNER_FIRST_REF_MIN_DEG
#define ROUTE_CORNER_FIRST_REF_MIN_DEG 0.0f
#endif
#ifndef ROUTE_CORNER_8_TRIGGER_DEG
#define ROUTE_CORNER_8_TRIGGER_DEG 90.0f
#endif

/* R route: initial two corners and final corner are left turns.
 * Heading is continuous encoder yaw in degrees, positive left.
 * Thresholds are provisional; no map coordinates are controller inputs. */
typedef struct {
    float reference_deg;
    float last_wrapped_deg;
    float continuous_deg;
    uint8_t initial_count;
    uint8_t stable_ticks;
    bool final_armed;
    bool final_done;
    bool turning;
} route_corner_detector_t;

typedef struct { bool second_90_complete; bool final_90_complete; } route_corner_output_t;

static inline void route_corner_init(route_corner_detector_t *d, float yaw_deg)
{
    *d = (route_corner_detector_t){0};
    d->reference_deg = yaw_deg;
    d->last_wrapped_deg = yaw_deg;
    d->continuous_deg = yaw_deg;
}

static inline route_corner_output_t route_corner_update(
    route_corner_detector_t *d, route_edge_sequence_state_t state,
    float yaw_deg, float yaw_rate_dps, bool line_visible, bool recovery)
{
    route_corner_output_t out = {false,false};
    if (!isfinite(yaw_deg)) return out;
    float step = yaw_deg - d->last_wrapped_deg;
    while (step > 180.0f) step -= 360.0f;
    while (step < -180.0f) step += 360.0f;
    d->continuous_deg += step;
    d->last_wrapped_deg = yaw_deg;
    yaw_deg = d->continuous_deg;
    if (state != ROUTE_SEQ_WAIT_SECOND_90 &&
        state != ROUTE_SEQ_WAIT_FINAL_90) return out;
    if (state == ROUTE_SEQ_WAIT_FINAL_90 && !d->final_armed) {
        d->final_armed = true;
        d->reference_deg = yaw_deg;
        d->turning = false;
        d->stable_ticks = 0;
    }
    if (recovery || !line_visible || !isfinite(yaw_deg) || !isfinite(yaw_rate_dps)) {
        d->stable_ticks = 0;
        return out;
    }
    if (d->final_done || (state == ROUTE_SEQ_WAIT_SECOND_90 && d->initial_count >= 2)) return out;
    float delta = yaw_deg - d->reference_deg;
    if (yaw_rate_dps > 8.0f && delta > 15.0f) d->turning = true;
    const float trigger = state == ROUTE_SEQ_WAIT_FINAL_90
        ? ROUTE_CORNER_8_TRIGGER_DEG : ROUTE_CORNER_1_TRIGGER_DEG;
    const bool early = trigger < 90.0f &&
        (state == ROUTE_SEQ_WAIT_FINAL_90 || d->initial_count == 1);
    if (early && d->turning && delta >= trigger && delta <= 105.0f &&
        yaw_rate_dps > 0.0f) {
        d->turning = false;
        d->stable_ticks = 0;
        if (state == ROUTE_SEQ_WAIT_FINAL_90) {
            d->final_done = true;
            out.final_90_complete = true;
        } else {
            ++d->initial_count;
            out.second_90_complete = true;
        }
        return out;
    }
    if (!d->turning || delta < 75.0f || delta > 105.0f || fabsf(yaw_rate_dps) > 5.0f) {
        d->stable_ticks = 0;
        return out;
    }
    if (++d->stable_ticks < 10U) return out;
    d->stable_ticks = 0;
    d->turning = false;
    /* A short yaw-rate pause around 75–80 degrees can confirm the first
     * corner early. Bound its stored heading increment for the second corner;
     * never modify the measured heading or the ordinary line PID. */
    if (state == ROUTE_SEQ_WAIT_SECOND_90 && d->initial_count == 0U &&
        ROUTE_CORNER_FIRST_REF_MIN_DEG > 0.0f && delta < ROUTE_CORNER_FIRST_REF_MIN_DEG)
        d->reference_deg += ROUTE_CORNER_FIRST_REF_MIN_DEG;
    else d->reference_deg = yaw_deg;
    if (state == ROUTE_SEQ_WAIT_SECOND_90) {
        ++d->initial_count;
        out.second_90_complete = d->initial_count == 2;
    } else {
        d->final_done = true;
        out.final_90_complete = true;
    }
    return out;
}
#endif
