#include <assert.h>
#include "route_field_feedback.h"
int main(void){
    field_goal_t a={0};
    assert(field_goal_update(&a,false,true,0,0,3,0,900000)==FIELD_GOAL_WAIT);
    assert(field_goal_update(&a,true,true,10000,0,3,0,900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&a,true,true,20000,2,3,0,900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&a,true,true,30000,4,3,0,900000)==FIELD_GOAL_REACHED);
    field_goal_t b={0};
    assert(field_goal_update(&b,true,true,10000,0,3,0,900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&b,true,false,20000,3,3,0,900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&b,true,false,910000,4,3,0,900000)==FIELD_GOAL_TIMEOUT);
    field_goal_t c={0};
    assert(field_goal_update(&c,true,true,10000,0,3,0,900000)==FIELD_GOAL_ADVANCE);
    assert(field_goal_update(&c,true,true,20000,121,3,0,900000)==FIELD_GOAL_TIMEOUT);
}
