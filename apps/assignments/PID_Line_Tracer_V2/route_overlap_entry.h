#ifndef ROUTE_OVERLAP_ENTRY_H
#define ROUTE_OVERLAP_ENTRY_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* One-shot local response to a persistent dark-dark overlap at the small-loop
 * entry. No map coordinates, no assistance on an invisible line or in
 * recovery, no restart. The ordinary line PID and ordered event gate remain. */
typedef struct {
    bool started, active;
    unsigned dark_ticks;
    uint32_t start_us;
    float start_mm;
} route_overlap_entry_t;

static inline void route_overlap_entry_reset(route_overlap_entry_t *a)
{
    *a = (route_overlap_entry_t){0};
}

static inline bool route_overlap_entry_update(route_overlap_entry_t *a,
    bool tracking, bool lap_clear, bool waiting_second_blue, bool visible,
    bool recovering, uint32_t now_us, float distance_mm, float lap_start_mm,
    float lap_yaw_deg, float yaw_rate_dps, float left, float right)
{
    const bool finite = isfinite(distance_mm) && isfinite(lap_start_mm) &&
        isfinite(lap_yaw_deg) && isfinite(yaw_rate_dps) && isfinite(left) && isfinite(right);
    if (!a->started && tracking && !lap_clear && waiting_second_blue && visible &&
        !recovering && finite && distance_mm-lap_start_mm <= 360.0f &&
        lap_yaw_deg >= -45.0f && left <= 12.0f && right <= 12.0f && yaw_rate_dps > -20.0f) {
        if (++a->dark_ticks >= 16U) {
            a->started = a->active = true;
            a->start_us = now_us;
            a->start_mm = distance_mm;
        }
    } else a->dark_ticks = 0;
    if (a->active && (!finite || !visible || recovering || !waiting_second_blue ||
        (uint32_t)(now_us-a->start_us) >= 650000U ||
        fabsf(distance_mm-a->start_mm) >= 45.0f || (left >= 70.0f && right <= 45.0f)))
        a->active = false;
    return a->active;
}
#endif
