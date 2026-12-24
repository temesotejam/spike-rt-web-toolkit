#ifndef ROUTE_PARTIAL_REJOIN_H
#define ROUTE_PARTIAL_REJOIN_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Before the last corner switch, allow the same evidence-based rejoin only
 * after the preceding crossing acquired its edge and settling has ended. */
static inline bool route_partial_rejoin_phase(bool done, bool allow_pre_final,
    bool waiting_final_corner, bool edge_acquired, bool settling)
{
    return done || (allow_pre_final && waiting_final_corner && edge_acquired && !settling);
}

/* After the phase gate accepts the final segment and the ordinary
 * recovery has had one second to find a complete edge, allow a consistently
 * asymmetric partial reflection to return to the normal (speed-ramped) PID.
 * No decision on symmetric, stale, or absent line observations. This gate
 * neither commands the motors nor changes the recovery time/distance limits. */
static inline bool route_partial_rejoin_ready(
    bool final_straight, bool recovering, uint32_t now_us, uint32_t recovery_us,
    bool transition, bool side_confident, unsigned side_ticks, unsigned min_ticks,
    int pending_side, int line_side, float left, float right)
{
    return final_straight && recovering &&
        (uint32_t)(now_us - recovery_us) >= 1000000U &&
        transition && side_confident && min_ticks > 0U && side_ticks >= min_ticks &&
        pending_side != 0 && pending_side == line_side &&
        isfinite(left) && isfinite(right) &&
        fabsf(left - right) >= 40.0f && fminf(left, right) <= 65.0f;
}

#endif
