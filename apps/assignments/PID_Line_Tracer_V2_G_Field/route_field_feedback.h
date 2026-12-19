#ifndef ROUTE_FIELD_FEEDBACK_H
#define ROUTE_FIELD_FEEDBACK_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Time-stamped sound state: manual tone is explicitly stopped rather than
 * calling a finite-duration speaker operation from the 10 ms control loop. */
typedef struct {
    bool active;
    uint32_t start_us;
} route_cross_tone_t;

static inline bool route_cross_tone_due(route_cross_tone_t *tone,
    uint32_t now_us, uint32_t duration_us)
{
    if (tone->active && (uint32_t)(now_us - tone->start_us) >= duration_us) {
        tone->active = false;
        return true;
    }
    return false;
}
static inline bool route_cross_completed(bool previous_right, bool target_right)
{
    return previous_right != target_right;
}

typedef enum {
    FIELD_GOAL_WAIT = 0, FIELD_GOAL_ADVANCE, FIELD_GOAL_REACHED, FIELD_GOAL_TIMEOUT
} field_goal_status_t;

typedef struct {
    field_goal_status_t status;
    unsigned red_ticks;
    uint32_t start_us;
    float start_mm;
} field_goal_t;

static inline field_goal_status_t field_goal_update(field_goal_t *goal,
    bool armed, bool red, uint32_t now_us, float distance_mm,
    unsigned confirm_ticks, float advance_mm, uint32_t limit_us)
{
    /* Zero advance is an immediate-brake confirmation mode. A candidate
     * starts braking on its first armed red sample, never waiting until
     * confirmation while moving. A false red cannot restart the robot. */
    if (advance_mm <= 0.0f) {
        if (goal->status == FIELD_GOAL_WAIT && armed && red) {
            goal->status = FIELD_GOAL_ADVANCE; /* braking / confirming */
            goal->start_mm = distance_mm;
            goal->start_us = now_us;
            goal->red_ticks = 1U;
        } else if (goal->status == FIELD_GOAL_ADVANCE) {
            if (!isfinite(distance_mm) || fabsf(distance_mm-goal->start_mm)>120.0f ||
                (uint32_t)(now_us-goal->start_us) >= limit_us) {
                goal->status = FIELD_GOAL_TIMEOUT;
                return goal->status;
            }
            if (red) ++goal->red_ticks;
            else goal->red_ticks = 0U;
        }
        if (goal->status == FIELD_GOAL_ADVANCE && goal->red_ticks >= confirm_ticks)
            goal->status = FIELD_GOAL_REACHED;
        return goal->status;
    }
    if (goal->status == FIELD_GOAL_WAIT) {
        if (!armed || !red) goal->red_ticks = 0U;
        else if (++goal->red_ticks >= confirm_ticks) {
            goal->status = FIELD_GOAL_ADVANCE;
            goal->start_mm = distance_mm;
            goal->start_us = now_us;
        }
    } else if (goal->status == FIELD_GOAL_ADVANCE) {
        if (!isfinite(distance_mm) || (uint32_t)(now_us - goal->start_us) >= limit_us)
            goal->status = FIELD_GOAL_TIMEOUT;
        else if (distance_mm - goal->start_mm >= advance_mm)
            goal->status = FIELD_GOAL_REACHED;
    }
    return goal->status;
}
#endif
