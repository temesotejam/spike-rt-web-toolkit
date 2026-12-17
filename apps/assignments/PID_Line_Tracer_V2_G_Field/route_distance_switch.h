#ifndef ROUTE_DISTANCE_SWITCH_H
#define ROUTE_DISTANCE_SWITCH_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Relative, signed encoder travel since an already-qualified edge change.
 * Do not advance during reverse recovery. Expiry/invalid input is a failure,
 * never an unqualified timed switch. */
typedef struct {
    bool valid;
    uint32_t start_us;
    float start_mm;
} route_distance_switch_t;

typedef enum { ROUTE_DISTANCE_WAIT, ROUTE_DISTANCE_READY, ROUTE_DISTANCE_FAILED } route_distance_status_t;

static inline void route_distance_switch_reset(route_distance_switch_t *d)
{
    *d=(route_distance_switch_t){0};
}

static inline void route_distance_switch_start(route_distance_switch_t *d,
    uint32_t now_us, float distance_mm)
{
    d->valid=isfinite(distance_mm);
    d->start_us=now_us;
    d->start_mm=distance_mm;
}

static inline route_distance_status_t route_distance_switch_update(
    const route_distance_switch_t *d, uint32_t now_us, float distance_mm,
    float target_mm, uint32_t max_us)
{
    if (!d->valid || !isfinite(distance_mm) || !isfinite(target_mm) ||
        target_mm <= 0.0f || max_us == 0U ||
        (uint32_t)(now_us-d->start_us) >= max_us) return ROUTE_DISTANCE_FAILED;
    return distance_mm-d->start_mm >= target_mm ? ROUTE_DISTANCE_READY : ROUTE_DISTANCE_WAIT;
}
#endif
