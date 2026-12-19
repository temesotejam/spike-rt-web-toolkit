#ifndef ROUTE_FIELD_PROFILE_H
#define ROUTE_FIELD_PROFILE_H

/* Runtime L/R select mirrored competition courses.
 * Both use bounded crossing qualification and final straight boost;
 * R additionally enables the validated initial straight boost.
 * The 20 mm stripe is a participant-reported specification, not a verified
 * official course dimension. */
#define ROUTE_FIELD_MODE 1
/* Branch-only test: 0 restores complete competition route. */
#ifndef POST_TRACE_STANDALONE
#define POST_TRACE_STANDALONE 1
#endif
/* User confirmed cup contact at red; disable extra forward travel. */
#ifndef POST_TRACE_NO_ADVANCE
#define POST_TRACE_NO_ADVANCE 1
#endif
#define ROUTE_LINE_WIDTH_MM 20.0f
#ifndef ROUTE_SEQUENCE_EXPERIMENT
#define ROUTE_SEQUENCE_EXPERIMENT 1
#endif
#ifndef ROUTE_T2_COLOR_ANCHOR
#define ROUTE_T2_COLOR_ANCHOR 1
#endif
#ifndef ROUTE_CROSS_GAP_US
#define ROUTE_CROSS_GAP_US 100000U
#endif
#ifndef ROUTE_CROSS_BASE_CAP_DPS
#define ROUTE_CROSS_BASE_CAP_DPS 85
#endif
#ifndef ROUTE_T2_BRANCH_BIAS_DPS
#define ROUTE_T2_BRANCH_BIAS_DPS -20.0f
#endif
#ifndef ROUTE_T2_BRANCH_MAX_US
#define ROUTE_T2_BRANCH_MAX_US 350000U
#endif
#ifndef ROUTE_MERGE_34
#define ROUTE_MERGE_34 0
#endif
#ifndef ROUTE_SETTLE_US
#define ROUTE_SETTLE_US 200000U
#endif
#ifndef ROUTE_PARTIAL_34
#define ROUTE_PARTIAL_34 1
#endif
#ifndef ROUTE_PARTIAL_BIAS_DPS
#define ROUTE_PARTIAL_BIAS_DPS 25.0f
#endif
#ifndef ROUTE_PARTIAL_MAX_US
#define ROUTE_PARTIAL_MAX_US 350000U
#endif
#ifndef BASE_SPEED_STRAIGHT
#define BASE_SPEED_STRAIGHT 185
#endif
#ifndef BASE_SPEED_TURN
#define BASE_SPEED_TURN 100
#endif
#ifndef LINE_TRANSITION_MAX_SPEED
#define LINE_TRANSITION_MAX_SPEED 95
#endif
#ifndef MAX_WHEEL_SPEED
#define MAX_WHEEL_SPEED 225
#endif
#ifndef ROUTE_T2_US
#define ROUTE_T2_US 300000U
#endif
#ifndef ROUTE_T6_US
#define ROUTE_T6_US 3000000U
#endif
#ifndef ROUTE_T7_US
#define ROUTE_T7_US 2500000U
#endif
#ifndef ROUTE_CORNER_1_TRIGGER_DEG
#define ROUTE_CORNER_1_TRIGGER_DEG 90.0f
#endif
#ifndef ROUTE_CORNER_8_TRIGGER_DEG
#define ROUTE_CORNER_8_TRIGGER_DEG 70.0f
#endif
#ifndef ROUTE_RECOVERY_OPPOSITE_REJOIN
#define ROUTE_RECOVERY_OPPOSITE_REJOIN 1
#endif
#ifndef ROUTE_LAP_MIN_DEG
#define ROUTE_LAP_MIN_DEG 250.0f
#endif
#ifndef ROUTE_IMU_HEADING
#define ROUTE_IMU_HEADING 1
#endif
#ifndef ROUTE_IMU_WEIGHT
#define ROUTE_IMU_WEIGHT 0.5f
#endif
#ifndef ROUTE_T2_ADAPTIVE_HEADING
#define ROUTE_T2_ADAPTIVE_HEADING 1
#endif
#ifndef ROUTE_LAP_ARM_ON_BLUE
#define ROUTE_LAP_ARM_ON_BLUE 1
#endif
#ifndef ROUTE_LAP_MIN_MM
#define ROUTE_LAP_MIN_MM 1000.0f
#endif
#ifndef ROUTE_LAP_EXIT_QUALIFY
#define ROUTE_LAP_EXIT_QUALIFY 1
#endif
#ifndef ROUTE_PARTIAL_FINAL_REJOIN
#define ROUTE_PARTIAL_FINAL_REJOIN 1
#endif
#ifndef ROUTE_DISTANCE_SWITCH
#define ROUTE_DISTANCE_SWITCH 1
#endif
#ifndef ROUTE_LAP_EXIT_LEFT_GATE
#define ROUTE_LAP_EXIT_LEFT_GATE 1
#endif
#ifndef ROUTE_CORNER_FIRST_REF_MIN_DEG
#define ROUTE_CORNER_FIRST_REF_MIN_DEG 80.0f
#endif
#ifndef ROUTE_CROSS_SECOND_GAP_US
#define ROUTE_CROSS_SECOND_GAP_US 300000U
#endif
#ifndef ROUTE_CROSS_FINAL_GAP_US
#define ROUTE_CROSS_FINAL_GAP_US 200000U
#endif
#ifndef ROUTE_PARTIAL_MIN_HOLD_US
#define ROUTE_PARTIAL_MIN_HOLD_US 60000U
#endif
#ifndef ROUTE_LATE_BRANCH_ASSIST
#define ROUTE_LATE_BRANCH_ASSIST 1
#endif
#ifndef ROUTE_PRE_FINAL_REJOIN
#define ROUTE_PRE_FINAL_REJOIN 1
#endif
#ifndef ROUTE_OVERLAP_ENTRY_ASSIST
#define ROUTE_OVERLAP_ENTRY_ASSIST 1
#endif
#ifndef ROUTE_FINAL_DARK_BLUE_ASSIST
#define ROUTE_FINAL_DARK_BLUE_ASSIST 1
#endif
#ifndef ROUTE_ARC_VISIBILITY_EXPERIMENT
#define ROUTE_ARC_VISIBILITY_EXPERIMENT 1
#endif

/* 2026-12-17: selected L/R stability and speed profile. */
#ifndef LR_CROSS1_LATE_BIAS
#define LR_CROSS1_LATE_BIAS 55.0f
#endif
#ifndef LR_CROSS1_EXTRA_MM
#define LR_CROSS1_EXTRA_MM 15.0f
#endif
#ifndef LR_CROSS1_EXTRA_US
#define LR_CROSS1_EXTRA_US 250000U
#endif
#ifndef LR_CROSS1_GAP
#define LR_CROSS1_GAP 150000U
#endif
#ifndef LR_CROSS2_BIAS
#define LR_CROSS2_BIAS 45.0f
#endif
#ifndef LR_FIRST_BOOST
#define LR_FIRST_BOOST 180.0f
#endif
#ifndef LR_FINAL_BLUE_BOOST
#define LR_FINAL_BLUE_BOOST 180.0f
#endif
#endif
