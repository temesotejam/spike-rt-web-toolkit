#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_sequence.h"

static route_edge_sequence_output_t update(
    route_edge_sequence_t *s, uint32_t t,
    bool turn2, bool final_turn,
    bool blue_left, bool blue_right,
    bool black_left, bool black_right)
{
    return route_edge_sequence_update(s, t, turn2, final_turn,
        blue_left, blue_right, black_left, black_right);
}

static void expect_event(route_edge_sequence_output_t out,
                         uint8_t event, route_edge_t edge)
{
    assert(out.edge_changed);
    assert(out.event_number == event);
    assert(out.edge == edge);
}

static void expect_no_event(route_edge_sequence_output_t out,
                            route_edge_t edge)
{
    assert(!out.edge_changed);
    assert(out.event_number == 0U);
    assert(out.edge == edge);
}

int main(void)
{
    route_edge_sequence_t s;
    route_edge_sequence_output_t out;
    const uint32_t t2 = 1000U;
    const uint32_t t6 = 2000U;
    const uint32_t t7 = 3000U;

    /* Start at OUTER. Early blue and final-turn signals must be ignored. */
    route_edge_sequence_init(&s, t2, t6, t7);
    out = update(&s, 10U, false, false, true, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);

    /* Event 1: second initial 90-degree curve completed. */
    out = update(&s, UINT32_MAX - 500U, true, false, false, false, false, true);
    expect_event(out, 1U, ROUTE_EDGE_INNER);

    /* Event 2 is timed from event 1, including uint32_t timer wraparound. */
    out = update(&s, 498U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_INNER);
    out = update(&s, 499U, false, false, false, false, false, true);
    expect_event(out, 2U, ROUTE_EDGE_OUTER);

    /* Event 3: first blue requires three consecutive samples. */
    out = update(&s, 600U, false, false, true, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 610U, false, false, true, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 620U, false, false, true, false, false, true);
    expect_event(out, 3U, ROUTE_EDGE_INNER);

    /* Event 4: blue must clear and black must be stable. */
    out = update(&s, 630U, false, false, false, false, true, false);
    expect_no_event(out, ROUTE_EDGE_INNER);
    out = update(&s, 640U, false, false, false, false, true, false);
    expect_no_event(out, ROUTE_EDGE_INNER);
    out = update(&s, 650U, false, false, false, false, true, false);
    expect_event(out, 4U, ROUTE_EDGE_OUTER);

    /* Second blue entry arms event 5, but does not toggle the selected edge. */
    out = update(&s, 660U, false, false, false, true, true, false);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 670U, false, false, false, true, true, false);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 680U, false, false, false, true, true, false);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    assert(out.state == ROUTE_SEQ_SECOND_BLUE_ACTIVE);

    /* Event 5: second blue-to-black transition. */
    out = update(&s, 690U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 700U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 710U, false, false, false, false, false, true);
    expect_event(out, 5U, ROUTE_EDGE_INNER);

    /* Event 6: T6 begins at event 5. */
    out = update(&s, 2709U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_INNER);
    out = update(&s, 2710U, false, false, false, false, false, true);
    expect_event(out, 6U, ROUTE_EDGE_OUTER);

    /* Event 7: T7 begins at event 6, not at event 5 or event 1. */
    out = update(&s, 5709U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);
    out = update(&s, 5710U, false, false, false, false, false, true);
    expect_event(out, 7U, ROUTE_EDGE_INNER);

    /* Event 8: final 90-degree curve completed; finish on OUTER. */
    out = update(&s, 5800U, false, false, false, false, false, true);
    expect_no_event(out, ROUTE_EDGE_INNER);
    out = update(&s, 5810U, false, true, false, false, false, true);
    expect_event(out, 8U, ROUTE_EDGE_OUTER);
    assert(out.state == ROUTE_SEQ_DONE);

    /* Further inputs cannot cause a ninth switch or restart the sequence. */
    out = update(&s, 9000U, true, true, true, true, true, true);
    expect_no_event(out, ROUTE_EDGE_OUTER);

    puts("route edge sequence tests: PASS (events 1..8, debounce, timer origins, wraparound, one-shot completion)");
    return 0;
}
