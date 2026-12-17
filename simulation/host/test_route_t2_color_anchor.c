#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_edge_sequence.h"

static route_edge_sequence_output_t tick(route_edge_sequence_t *s, uint32_t t,
                                         bool second, bool blue, bool black)
{
    return route_edge_sequence_update(s, t, second, false, blue, false,
                                      false, black);
}

int main(void)
{
    route_edge_sequence_t s;
    route_edge_sequence_init(&s, 100U, 200U, 300U);
    assert(tick(&s, UINT32_MAX - 1000U, true, false, true).event_number == 1U);
    /* Time alone, black alone and transient blue must not toggle the edge. */
    assert(!tick(&s, UINT32_MAX - 800U, false, false, true).edge_changed);
    assert(!tick(&s, UINT32_MAX - 700U, false, true, false).edge_changed);
    assert(!tick(&s, UINT32_MAX - 690U, false, false, true).edge_changed);
    assert(!s.t2_blue_seen);
    assert(!tick(&s, UINT32_MAX - 150U, false, true, false).edge_changed);
    assert(!tick(&s, UINT32_MAX - 140U, false, true, false).edge_changed);
    assert(!tick(&s, UINT32_MAX - 130U, false, true, false).edge_changed);
    assert(s.t2_blue_seen);
    /* White or mixed blue/black do not qualify black reacquisition. */
    assert(!tick(&s, UINT32_MAX - 120U, false, false, false).edge_changed);
    assert(!tick(&s, UINT32_MAX - 110U, false, true, true).edge_changed);
    assert(!tick(&s, UINT32_MAX - 90U, false, false, true).edge_changed);
    assert(!tick(&s, UINT32_MAX - 80U, false, false, true).edge_changed);
    assert(!tick(&s, UINT32_MAX - 70U, false, false, true).edge_changed);
    assert(s.t2_black_seen);
    assert(!tick(&s, 28U, false, false, true).edge_changed);
    assert(!tick(&s, 29U, false, false, false).edge_changed);
    assert(tick(&s, 30U, false, false, true).event_number == 2U);
    assert(s.edge == ROUTE_EDGE_OUTER);
    /* Next independent blue must still qualify three consecutive updates. */
    assert(!tick(&s, 40U, false, true, false).edge_changed);
    assert(!tick(&s, 50U, false, true, false).edge_changed);
    assert(tick(&s, 60U, false, true, false).event_number == 3U);
    puts("T2 color anchor tests: PASS");
    return 0;
}
