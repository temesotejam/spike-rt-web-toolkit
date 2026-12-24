#ifndef ROUTE_CROSS_REACQUIRE_H
#define ROUTE_CROSS_REACQUIRE_H

#include <stdbool.h>
#include <stdint.h>
#include "route_edge_sequence.h"

/* Stage-specific observation gap only. The crossing controller still
 * suppresses bias on invisible samples and retains its original hard
 * travel/time limits and confirmation rule. */
static inline uint32_t route_cross_gap_for_state(route_edge_sequence_state_t state,
    uint32_t ordinary_us, uint32_t second_us, uint32_t final_us)
{
    if (state == ROUTE_SEQ_WAIT_FIRST_BLUE) return second_us;
    if (state == ROUTE_SEQ_DONE) return final_us;
    return ordinary_us;
}

/* Event 4 can arrive immediately after event 3. Retain only an already
 * active entry assist if early; never start/restart it or change its sign.
 * The original visible/line-loss and max-pulse gates remain authoritative. */
static inline bool route_partial_continue(bool active, uint32_t now_us,
    uint32_t start_us, uint32_t min_hold_us)
{
    return active && (uint32_t)(now_us-start_us) < min_hold_us;
}

#endif
