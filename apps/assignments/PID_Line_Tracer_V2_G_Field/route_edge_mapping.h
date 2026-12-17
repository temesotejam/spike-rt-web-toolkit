#ifndef ROUTE_EDGE_MAPPING_H
#define ROUTE_EDGE_MAPPING_H
#include "route_edge_sequence.h"

/* R course starts downward, then turns left twice (image: down -> right -> up).
 * The outside edge is therefore the robot's right edge initially.
 * INNER/OUTER in the sequence are parity labels, NOT local circle geometry.
 * On the clockwise small circle, the local inner edge is robot-right,
 * corresponding to sequence OUTER after event 4.
 * Mirror the physical edge for L; route-specific yaw and sensor gates
 * are mirrored independently in the controller.
 * Firmware convention: right edge = B dark / D white.
 */
static inline bool route_active_right_boundary(bool right_course, route_edge_t edge)
{
    return right_course == (edge == ROUTE_EDGE_OUTER);
}
#endif
