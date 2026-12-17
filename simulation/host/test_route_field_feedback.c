#include <assert.h>
#include <stdint.h>
#include "../../apps/assignments/PID_Line_Tracer_V2/route_field_feedback.h"

int main(void)
{
    assert(route_cross_completed(false, true));
    assert(route_cross_completed(true, false));
    assert(!route_cross_completed(false, false));
    route_cross_tone_t tone = {true, UINT32_MAX - 29999U};
    assert(!route_cross_tone_due(&tone, 20000U, 70000U));
    assert(route_cross_tone_due(&tone, 40000U, 70000U));
    assert(!route_cross_tone_due(&tone, 50000U, 70000U));
    field_goal_t goal = {0};
    assert(field_goal_update(&goal, false, true, 0, 0, 3, 25, 900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&goal, true, true, 10000, 0, 3, 25, 900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&goal, true, false, 20000, 1, 3, 25, 900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&goal, true, true, 30000, 2, 3, 25, 900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&goal, true, true, 40000, 3, 3, 25, 900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&goal, true, true, 50000, 4, 3, 25, 900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&goal, false, false, 100000, 28.9f, 3, 25, 900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&goal, false, false, 110000, 29, 3, 25, 900000)==FIELD_GOAL_REACHED);
    goal = (field_goal_t){.status=FIELD_GOAL_ADVANCE,.start_mm=10,.start_us=0};
    assert(field_goal_update(&goal, false, false, 900000, 11, 3, 25, 900000)==FIELD_GOAL_TIMEOUT);
    return 0;
}
