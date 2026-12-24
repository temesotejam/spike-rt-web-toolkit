#ifndef ROUTE_BRANCH_ASSIST_H
#define ROUTE_BRANCH_ASSIST_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Event-2 local relative-heading assistance. It is enabled only after a
 * qualified blue observation, and only while the ordinary tracker sees a
 * line and is not recovering. A bounded window can delay the existing
 * black-reacquisition event; exhaustion falls back to the unmodified
 * color/timer gate, not to an open-loop edge switch. */
typedef struct {
    bool reference_valid;
    float reference_deg;
} route_branch_assist_t;

static inline void route_branch_assist_reset(route_branch_assist_t *a)
{
    *a = (route_branch_assist_t){0};
}

static inline void route_branch_assist_reference(route_branch_assist_t *a, float yaw_deg)
{
    a->reference_valid = isfinite(yaw_deg);
    a->reference_deg = a->reference_valid ? yaw_deg : 0.0f;
}

static inline bool route_branch_assist_window(
    const route_branch_assist_t *a, bool started, uint32_t now_us, uint32_t start_us,
    float distance_mm, float start_mm, uint32_t max_us, float max_mm, float yaw_deg)
{
    return a->reference_valid && started && isfinite(yaw_deg) &&
        isfinite(distance_mm) && isfinite(start_mm) && isfinite(max_mm) &&
        max_mm > 0 && (uint32_t)(now_us-start_us) < max_us &&
        fabsf(distance_mm-start_mm) < max_mm;
}

static inline float route_branch_assist_error(
    const route_branch_assist_t *a, float yaw_deg, float target_deg)
{
    if (!a->reference_valid || !isfinite(yaw_deg) || !isfinite(target_deg)) return 0.0f;
    return target_deg-remainderf(yaw_deg-a->reference_deg,360.0f);
}

static inline bool route_branch_assist_ready(
    const route_branch_assist_t *a, bool window, float yaw_deg, float target_deg)
{
    return !window || route_branch_assist_error(a,yaw_deg,target_deg) <= 0.0f;
}

static inline float route_branch_assist_bias(
    const route_branch_assist_t *a, bool window, bool wait_t2, bool blue_qualified,
    bool black_qualified, bool assist_on_blue, bool visible, bool recovering,
    float yaw_deg, float target_deg, float kp, float max_dps)
{
    if (!window || !wait_t2 || !blue_qualified ||
        !(black_qualified || assist_on_blue) || !visible || recovering ||
        !isfinite(kp) || !isfinite(max_dps) || kp <= 0.0f || max_dps <= 0.0f) return 0.0f;
    /* Direction convention for R: negative differential command turns left.
     * The PID remains active; never apply a corrective bias in the opposite
     * direction if this local heading target is already satisfied. */
    return -fminf(max_dps,fmaxf(0.0f,kp*route_branch_assist_error(a,yaw_deg,target_deg)));
}
/* A second, one-shot observation-qualified assist. Its reference is latched
 * at the first blue recognition, not the global heading or a map angle. */
typedef struct {
    route_branch_assist_t reference;
    bool started;
    uint32_t start_us;
    float start_mm;
} route_late_branch_t;

static inline void route_late_branch_reset(route_late_branch_t *a)
{
    *a = (route_late_branch_t){0};
}

static inline bool route_late_branch_try_start(route_late_branch_t *a,
    bool early_started, bool early_window, bool wait_t2, bool black_qualified,
    bool visible, bool recovering, float left, float right, float yaw_deg,
    uint32_t now_us, float distance_mm)
{
    if (a->started || !early_started || early_window || !wait_t2 ||
        !black_qualified || !visible || recovering ||
        !isfinite(left) || !isfinite(right) || !isfinite(distance_mm) ||
        left > 45.0f || right > 30.0f ||
        route_branch_assist_error(&a->reference, yaw_deg, 18.0f) <= 0.0f)
        return false;
    a->started = true;
    a->start_us = now_us;
    a->start_mm = distance_mm;
    return true;
}

static inline bool route_late_branch_window(const route_late_branch_t *a,
    uint32_t now_us, float distance_mm, float yaw_deg)
{
    return route_branch_assist_window(&a->reference, a->started, now_us,
        a->start_us, distance_mm, a->start_mm, 600000U, 40.0f, yaw_deg);
}
#endif
