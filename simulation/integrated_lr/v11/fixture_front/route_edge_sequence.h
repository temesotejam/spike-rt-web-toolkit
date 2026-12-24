#ifndef ROUTE_EDGE_SEQUENCE_H
#define ROUTE_EDGE_SEQUENCE_H

/*
 * R-course edge-selection sequence.
 *
 * This is a deterministic event/timer controller only. It does not infer
 * 90-degree curve completion or classify RGB samples; the caller supplies
 * those qualified observations. The line-following PID remains responsible
 * for continuous steering at all times.
 */
#include <stdbool.h>
#include <stdint.h>

#define ROUTE_EDGE_CONFIRM_TICKS 3U
#ifndef ROUTE_T2_COLOR_ANCHOR
#define ROUTE_T2_COLOR_ANCHOR 0
#endif

typedef enum {
    ROUTE_EDGE_OUTER = 0,
    ROUTE_EDGE_INNER = 1
} route_edge_t;

typedef enum {
    ROUTE_SEQ_WAIT_SECOND_90 = 0,
    ROUTE_SEQ_WAIT_T2,
    ROUTE_SEQ_WAIT_FIRST_BLUE,
    ROUTE_SEQ_FIRST_BLUE_ACTIVE,
    ROUTE_SEQ_WAIT_SECOND_BLUE,
    ROUTE_SEQ_SECOND_BLUE_ACTIVE,
    ROUTE_SEQ_WAIT_T6,
    ROUTE_SEQ_WAIT_T7,
    ROUTE_SEQ_WAIT_FINAL_90,
    ROUTE_SEQ_DONE
} route_edge_sequence_state_t;

typedef struct {
    route_edge_t edge;
    route_edge_sequence_state_t state;
    uint32_t state_start_us;
    uint32_t t2_us;
    uint32_t t6_us;
    uint32_t t7_us;
    uint8_t blue_ticks;
    uint8_t black_ticks;
    bool t2_blue_seen;
    bool t2_black_seen;
    bool t2_heading_ready; /* Optional bounded branch-heading gate. */
    bool distance_switch_enabled;
    bool distance_switch_ready;
    bool t5_exit_ready; /* Optional bounded last-blue exit gate. */
    uint32_t t2_black_start_us;
} route_edge_sequence_t;

typedef struct {
    bool edge_changed;
    uint8_t event_number; /* 1..8 when an edge switch occurs; 0 otherwise. */
    route_edge_t edge;
    route_edge_sequence_state_t state;
} route_edge_sequence_output_t;

static inline void route_edge_sequence_init(
    route_edge_sequence_t *sequence,
    uint32_t t2_us,
    uint32_t t6_us,
    uint32_t t7_us)
{
    sequence->edge = ROUTE_EDGE_OUTER;
    sequence->state = ROUTE_SEQ_WAIT_SECOND_90;
    sequence->state_start_us = 0U;
    sequence->t2_us = t2_us;
    sequence->t6_us = t6_us;
    sequence->t7_us = t7_us;
    sequence->blue_ticks = 0U;
    sequence->black_ticks = 0U;
    sequence->t2_blue_seen = false;
    sequence->t2_black_seen = false;
    sequence->t2_heading_ready = true;
    sequence->t5_exit_ready = true;
    sequence->distance_switch_enabled = false;
    sequence->distance_switch_ready = false;
    sequence->t2_black_start_us = 0U;
}

static inline void route_edge_sequence_toggle(
    route_edge_sequence_t *sequence,
    route_edge_sequence_output_t *output,
    uint8_t event_number)
{
    sequence->edge = sequence->edge == ROUTE_EDGE_OUTER
        ? ROUTE_EDGE_INNER : ROUTE_EDGE_OUTER;
    output->edge_changed = true;
    output->event_number = event_number;
    output->edge = sequence->edge;
}

static inline bool route_edge_sequence_confirm(
    uint8_t *counter,
    bool condition)
{
    if (!condition) {
        *counter = 0U;
        return false;
    }
    if (*counter < ROUTE_EDGE_CONFIRM_TICKS) {
        ++(*counter);
    }
    return *counter >= ROUTE_EDGE_CONFIRM_TICKS;
}

/* Drop expired exit-blue evidence without toggling the target edge. */
static inline void route_edge_sequence_expire_exit_blue(route_edge_sequence_t *sequence)
{
    if (sequence->state == ROUTE_SEQ_WAIT_SECOND_BLUE ||
        sequence->state == ROUTE_SEQ_SECOND_BLUE_ACTIVE) {
        sequence->state = ROUTE_SEQ_WAIT_SECOND_BLUE;
        sequence->blue_ticks = 0U;
        sequence->black_ticks = 0U;
        sequence->t5_exit_ready = false;
    }
}

/*
 * Inputs:
 * - second_90_complete: one-shot/qualified completion of the second initial
 *   90-degree curve (event 1).
 * - final_90_complete: one-shot/qualified completion of the final 90-degree
 *   curve before the goal (event 8).
 * - blue_*: current sensor color classes are BLUE.
 * - black_*: current sensor color classes are BLACK.
 *
 * Blue is considered present if either sensor sees blue. Black reacquisition
 * requires blue to be absent on both sensors and at least one sensor to see
 * black for ROUTE_EDGE_CONFIRM_TICKS consecutive control updates.
 *
 * Event order:
 * 1: second initial 90-degree curve complete -> OUTER to INNER
 * 2: T2 elapsed from event 1 (or qualified blue-to-black + T2 in
 *    the opt-in color-anchor experiment) -> INNER to OUTER
 * 3: first blue confirmed -> OUTER to INNER
 * 4: first blue cleared and black reacquired -> INNER to OUTER
 * 5: second blue cleared and black reacquired -> OUTER to INNER
 * 6: T6 elapsed from event 5 -> INNER to OUTER
 * 7: T7 elapsed from event 6 -> OUTER to INNER
 * 8: final 90-degree curve complete -> INNER to OUTER
 *
 * Unsigned subtraction makes timer checks safe across uint32_t wraparound.
 */
static inline route_edge_sequence_output_t route_edge_sequence_update(
    route_edge_sequence_t *sequence,
    uint32_t now_us,
    bool second_90_complete,
    bool final_90_complete,
    bool blue_left,
    bool blue_right,
    bool black_left,
    bool black_right)
{
    route_edge_sequence_output_t output = {false, 0U, sequence->edge, sequence->state};
    const bool blue_present = blue_left || blue_right;
    const bool black_reacquired =
        !blue_present && (black_left || black_right);

    switch (sequence->state) {
    case ROUTE_SEQ_WAIT_SECOND_90:
        if (second_90_complete) {
            route_edge_sequence_toggle(sequence, &output, 1U);
            sequence->state_start_us = now_us;
            sequence->state = ROUTE_SEQ_WAIT_T2;
        }
        break;

    case ROUTE_SEQ_WAIT_T2:
#if ROUTE_T2_COLOR_ANCHOR
        /* Event 2 occurs at the large-loop entry junction, not at a
         * fixed interval from the preceding corner. Qualify blue then
         * black; t2_us becomes the bounded post-clear delay. */
        if (!sequence->t2_blue_seen) {
            sequence->t2_blue_seen = route_edge_sequence_confirm(&sequence->blue_ticks, blue_present);
        } else if (!sequence->t2_black_seen &&
                 route_edge_sequence_confirm(&sequence->black_ticks, black_reacquired)) {
            sequence->t2_black_seen = true;
            sequence->t2_black_start_us = now_us;
        }
        if (sequence->t2_black_seen && black_reacquired && sequence->t2_heading_ready &&
            (uint32_t)(now_us - sequence->t2_black_start_us) >= sequence->t2_us) {
#else
        if ((uint32_t)(now_us - sequence->state_start_us) >= sequence->t2_us) {
#endif
            route_edge_sequence_toggle(sequence, &output, 2U);
            sequence->state = ROUTE_SEQ_WAIT_FIRST_BLUE;
            sequence->blue_ticks = 0U;
        }
        break;

    case ROUTE_SEQ_WAIT_FIRST_BLUE:
        if (route_edge_sequence_confirm(&sequence->blue_ticks, blue_present)) {
            route_edge_sequence_toggle(sequence, &output, 3U);
            sequence->state = ROUTE_SEQ_FIRST_BLUE_ACTIVE;
            sequence->black_ticks = 0U;
        }
        break;

    case ROUTE_SEQ_FIRST_BLUE_ACTIVE:
        if (route_edge_sequence_confirm(&sequence->black_ticks, black_reacquired)) {
            route_edge_sequence_toggle(sequence, &output, 4U);
            sequence->state = ROUTE_SEQ_WAIT_SECOND_BLUE;
            sequence->blue_ticks = 0U;
        }
        break;

    case ROUTE_SEQ_WAIT_SECOND_BLUE:
        /* The second blue entry arms event 5 but does not change the edge. */
        if (route_edge_sequence_confirm(&sequence->blue_ticks, blue_present)) {
            sequence->state = ROUTE_SEQ_SECOND_BLUE_ACTIVE;
            sequence->black_ticks = 0U;
        }
        break;

    case ROUTE_SEQ_SECOND_BLUE_ACTIVE:
        if (route_edge_sequence_confirm(&sequence->black_ticks, black_reacquired) && sequence->t5_exit_ready) {
            route_edge_sequence_toggle(sequence, &output, 5U);
            sequence->distance_switch_ready = false;
            sequence->state_start_us = now_us;
            sequence->state = ROUTE_SEQ_WAIT_T6;
        }
        break;

    case ROUTE_SEQ_WAIT_T6:
        if (sequence->distance_switch_enabled ? sequence->distance_switch_ready :
            (uint32_t)(now_us - sequence->state_start_us) >= sequence->t6_us) {
            route_edge_sequence_toggle(sequence, &output, 6U);
            sequence->distance_switch_ready = false;
            sequence->state_start_us = now_us;
            sequence->state = ROUTE_SEQ_WAIT_T7;
        }
        break;

    case ROUTE_SEQ_WAIT_T7:
        if (sequence->distance_switch_enabled ? sequence->distance_switch_ready :
            (uint32_t)(now_us - sequence->state_start_us) >= sequence->t7_us) {
            route_edge_sequence_toggle(sequence, &output, 7U);
            sequence->distance_switch_ready = false;
            sequence->state = ROUTE_SEQ_WAIT_FINAL_90;
        }
        break;

    case ROUTE_SEQ_WAIT_FINAL_90:
        if (final_90_complete) {
            route_edge_sequence_toggle(sequence, &output, 8U);
            sequence->state = ROUTE_SEQ_DONE;
        }
        break;

    case ROUTE_SEQ_DONE:
    default:
        break;
    }

    output.edge = sequence->edge;
    output.state = sequence->state;
    return output;
}

#endif /* ROUTE_EDGE_SEQUENCE_H */
