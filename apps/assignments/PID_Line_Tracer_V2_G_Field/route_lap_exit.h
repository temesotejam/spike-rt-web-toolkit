#ifndef ROUTE_LAP_EXIT_H
#define ROUTE_LAP_EXIT_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* The loop's exit paint can be seen in fragments. Qualify entry using the
 * existing lap/blue gate, remember the most recent blue while the normal
 * line tracker is valid, then allow event 5 only after the turn and a
 * minimum blue-free interval. Black is still qualified by the sequence.
 * No absolute course position or open-loop steering is used. */
typedef struct {
    bool blue_seen;
    uint32_t last_blue_us;
    float last_blue_mm;
} route_lap_exit_t;

typedef struct {
    bool ready;
    bool expired;
} route_lap_exit_output_t;

static inline void route_lap_exit_reset(route_lap_exit_t *exit)
{
    *exit = (route_lap_exit_t){0};
}

static inline route_lap_exit_output_t route_lap_exit_update(
    route_lap_exit_t *exit, uint32_t now_us, float distance_mm, float lap_yaw_deg,
    bool blue, float min_yaw_deg, uint32_t clear_us, uint32_t max_age_us, float max_mm)
{
    route_lap_exit_output_t output = {false,false};
    if (!isfinite(distance_mm) || !isfinite(lap_yaw_deg) ||
        !isfinite(min_yaw_deg) || !isfinite(max_mm) ||
        min_yaw_deg < 0.0f || max_mm <= 0.0f || max_age_us <= clear_us) {
        output.expired = exit->blue_seen;
        route_lap_exit_reset(exit);
        return output;
    }
    if (blue) {
        exit->blue_seen = true;
        exit->last_blue_us = now_us;
        exit->last_blue_mm = distance_mm;
    }
    if (!exit->blue_seen) return output;
    const uint32_t age = now_us-exit->last_blue_us;
    if (age >= max_age_us || fabsf(distance_mm-exit->last_blue_mm) >= max_mm) {
        output.expired = true;
        route_lap_exit_reset(exit);
        return output;
    }
    output.ready = !blue && age >= clear_us && fabsf(lap_yaw_deg) >= min_yaw_deg;
    return output;
}
#endif
