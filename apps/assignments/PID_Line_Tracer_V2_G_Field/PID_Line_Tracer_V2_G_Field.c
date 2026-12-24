/*
 * PID_Line_Tracer_V2_G_Field.c
 *
 * SPIKE-RT v0.2.0の標準APIのみを使用します。カーネルやデバイスドライバは変更しません。
 *
 * 機体・ポート構成:
 *   左モーター       E（反時計回り）
 *   右モーター       A（時計回り）
 *   左カラーセンサー B
 *   右カラーセンサー D
 *   開始・停止用フォースセンサー C
 *
 * モード選択:
 *   Hub左・右ボタン -> ライントレース／校正／データ出力を選択
 *   Hub中央ボタン   -> 決定
 *   フォースセンサーC短押し -> 走行開始／終了
 *   フォースセンサーC長押し（5秒） -> プログラム終了
 *
 * 走行データ:
 *   走行中のセンサー値・オドメトリ・モーター指令をRAMに記録。
 *   走行終了後はモード選択画面に戻り、USBシリアルからCSV形式で出力可能。
 *
 * 校正時の機体配置:
 *   左右のカラーセンサーを白い面に置き、機体を進行方向と直角に交わる
 *   黒いラインに向けてまっすぐ配置します。
 *   機体を前進させ、横断ラインを次の順番で通過します。
 *       白 -> 黒 -> 白
 *   左右のセンサーを個別に測定し、それぞれの白・黒の反射光を校正します。
 *   校正に成功すると、モード選択画面に戻ります。
 *
 * V2の主な機能:
 *   - 10ms周期の通知とセマフォによる制御タスクの起床。
 *   - fch_hrt()を使った実際の経過時間の測定。
 *   - ラインを横切る白・黒・白の移動校正。
 *   - RGB_Iを唯一の表面観測として取得し、反射量とHSVをソフトウェアで派生。
 *   - センサーごとの反射光正規化とRGB色分類。
 *   - 微分項のフィルタと積分アンチワインドアップ。
 *   - 基準速度の適応調整とモーター指令値の制限。
 *   - 車輪エンコーダだけを使う差動二輪オドメトリで相対位置・方位を推定。
 *   - B/DカラーセンサーのRGB合計から従来反射量を再現し、PID偏差として操舵に使用。
 *   - ライン状態、RGB、派生HSV、色分類、PID各項、車輪実測値を10HzでRAMに記録。
 *   - 直前の走行データと校正データをUSBシリアルへCSV出力。
 *   - フォースセンサーCの5秒長押しで、全モードからプログラムを終了。
 *   - Hub RGBライトでB/Dのライン認識状態を待機中・走行中に色表示。
 */

#include <kernel.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <t_syslog.h>
#include <syssvc/serial.h>
#include <serial/serial.h>

#include "PID_Line_Tracer_V2_G_Field.h"
/* Explicit host A/B macros continue to select the original test path.
 * A normal firmware build selects L or R competition course at runtime. */
#if !defined(ROUTE_SEQUENCE_EXPERIMENT)
#include "route_field_profile.h"
#endif
#ifndef ROUTE_FIELD_MODE
#define ROUTE_FIELD_MODE 0
#endif
#include "route_field_feedback.h"
#include "route_distance_observer.h"
#include "route_temporal_observer.h"
#include "route_distance_observer_ensemble.h"
/* Bounded per-stage crossing qualification and straight-speed scheduling.
 * Defaults here preserve the previous behavior for A/B builds; the normal
 * competition profile pins the validated parameters. */
#ifndef LR_CROSS1_GAP
#define LR_CROSS1_GAP ROUTE_CROSS_GAP_US
#endif
#ifndef LR_CROSS2_GAP
#define LR_CROSS2_GAP ROUTE_CROSS_SECOND_GAP_US
#endif
#ifndef LR_CROSS8_GAP
#define LR_CROSS8_GAP ROUTE_CROSS_FINAL_GAP_US
#endif
#ifndef LR_CROSS1_LATE_BIAS
#define LR_CROSS1_LATE_BIAS LR_CROSS1_BIAS
#endif
#ifndef LR_CROSS2_LATE_BIAS
#define LR_CROSS2_LATE_BIAS LR_CROSS2_BIAS
#endif
#ifndef LR_CROSS1_LATE_US
#define LR_CROSS1_LATE_US 650000U
#endif
#ifndef LR_CROSS2_LATE_US
#define LR_CROSS2_LATE_US 650000U
#endif
#ifndef LR_CROSS2_EXTRA_MM
#define LR_CROSS2_EXTRA_MM 0.0f
#endif
#ifndef LR_CROSS2_EXTRA_US
#define LR_CROSS2_EXTRA_US 0U
#endif
#ifndef LR_CROSS2_BIAS
#define LR_CROSS2_BIAS 35.0f
#endif
#ifndef LR_CROSS1_EXTRA_MM
#define LR_CROSS1_EXTRA_MM 0.0f
#endif
#ifndef LR_CROSS1_EXTRA_US
#define LR_CROSS1_EXTRA_US 0U
#endif
#ifndef LR_CROSS1_BIAS
#define LR_CROSS1_BIAS 35.0f
#endif
#ifndef LR_CROSS8_EXTRA_MM
#define LR_CROSS8_EXTRA_MM 0.0f
#endif
#ifndef LR_CROSS8_EXTRA_US
#define LR_CROSS8_EXTRA_US 0U
#endif
#ifndef LR_CROSS8_BIAS
#define LR_CROSS8_BIAS 35.0f
#endif
#ifndef LR_FIRST_BOOST
#define LR_FIRST_BOOST 0.0f
#endif
#ifndef LR_BOTTOM_BOOST
#define LR_BOTTOM_BOOST 0.0f
#endif
#ifndef LR_FINAL_BOOST
#define LR_FINAL_BOOST 0.0f
#endif
#ifndef LR_FINAL_BLUE_BOOST
#define LR_FINAL_BLUE_BOOST 0.0f
#endif
#ifndef LR_BOOST_ERROR_LIMIT
#define LR_BOOST_ERROR_LIMIT 18.0f
#endif
#ifndef LR_BOOST_CURVE_LIMIT
#define LR_BOOST_CURVE_LIMIT 0.9f
#endif
#ifndef LR_BOOST_YAW_LIMIT
#define LR_BOOST_YAW_LIMIT 16.0f
#endif
#ifndef LR_BOOST_RAMP
#define LR_BOOST_RAMP 220.0f
#endif

#ifndef ROUTE_CROSS_TONE_US
#define ROUTE_CROSS_TONE_US 70000U
#endif
#ifndef ROUTE_GOAL_LIMIT_US
#define ROUTE_GOAL_LIMIT_US 900000U
#endif

#include "route_edge_sequence.h"
#include "route_corner_detector.h"
#include "route_heading_fusion.h"
#include "yaw_observer_v8.h"
#include "feature_anchor_v8.h"
#include "route_branch_assist.h"
#include "route_overlap_entry.h"
#include "route_lap_exit.h"
#include "route_partial_rejoin.h"
#include "route_distance_switch.h"
#ifndef ROUTE_DISTANCE_SWITCH
#define ROUTE_DISTANCE_SWITCH 0
#endif
#ifndef ROUTE_T6_DIST_MM
#define ROUTE_T6_DIST_MM 220.0f
#endif
#ifndef ROUTE_T7_DIST_MM
#define ROUTE_T7_DIST_MM 240.0f
#endif
#ifndef ROUTE_DISTANCE_SWITCH_MAX_US
#define ROUTE_DISTANCE_SWITCH_MAX_US 8000000U
#endif
#ifndef ROUTE_LAP_EXIT_LEFT_GATE
#define ROUTE_LAP_EXIT_LEFT_GATE 0
#endif
#ifndef ROUTE_LAP_EXIT_LEFT_MAX
#define ROUTE_LAP_EXIT_LEFT_MAX 85.0f
#endif
#ifndef ROUTE_PARTIAL_FINAL_REJOIN
#define ROUTE_PARTIAL_FINAL_REJOIN 0
#endif
#ifndef ROUTE_LAP_EXIT_QUALIFY
#define ROUTE_LAP_EXIT_QUALIFY 0
#endif
#ifndef ROUTE_LAP_EXIT_MIN_DEG
#define ROUTE_LAP_EXIT_MIN_DEG 295.0f
#endif
#ifndef ROUTE_LAP_EXIT_CLEAR_US
#define ROUTE_LAP_EXIT_CLEAR_US 100000U
#endif
#ifndef ROUTE_LAP_EXIT_MAX_AGE_US
#define ROUTE_LAP_EXIT_MAX_AGE_US 1000000U
#endif
#ifndef ROUTE_LAP_EXIT_MAX_MM
#define ROUTE_LAP_EXIT_MAX_MM 80.0f
#endif
#ifndef ROUTE_T2_ADAPTIVE_HEADING
#define ROUTE_T2_ADAPTIVE_HEADING 0
#endif
#ifndef ROUTE_OVERLAP_ENTRY_ASSIST
#define ROUTE_OVERLAP_ENTRY_ASSIST 0
#endif
/* Independent opt-in host experiments. Do not enable these in the real
 * firmware default until the remaining regression and hardware tests pass. */
#ifndef ROUTE_FINAL_DARK_BLUE_ASSIST
#define ROUTE_FINAL_DARK_BLUE_ASSIST 0
#endif
#ifndef ROUTE_ARC_VISIBILITY_EXPERIMENT
#define ROUTE_ARC_VISIBILITY_EXPERIMENT 0
#endif
#ifndef ARC_BLACK_CAP
#define ARC_BLACK_CAP 0.25f
#endif
#ifndef ARC_CROSS7_GAP
#define ARC_CROSS7_GAP 300000U
#endif
#ifndef ARC_CROSS7_MM
#define ARC_CROSS7_MM 125.0f
#endif
#ifndef ARC_CROSS7_US
#define ARC_CROSS7_US 1900000U
#endif
#ifndef ARC_CROSS7_LATE_US
#define ARC_CROSS7_LATE_US 1100000U
#endif
#ifndef ARC_CROSS7_BIAS
#define ARC_CROSS7_BIAS 55.0f
#endif

#ifndef ROUTE_LATE_BRANCH_ASSIST
#define ROUTE_LATE_BRANCH_ASSIST 0
#endif
#ifndef ROUTE_PRE_FINAL_REJOIN
#define ROUTE_PRE_FINAL_REJOIN 0
#endif
#ifndef ROUTE_T2_ADAPT_TARGET_DEG
#define ROUTE_T2_ADAPT_TARGET_DEG 10.0f
#endif
#ifndef ROUTE_T2_ADAPT_KP
#define ROUTE_T2_ADAPT_KP 5.0f
#endif
#ifndef ROUTE_T2_ADAPT_MAX_DPS
#define ROUTE_T2_ADAPT_MAX_DPS 40.0f
#endif
#ifndef ROUTE_T2_ADAPT_BLUE
#define ROUTE_T2_ADAPT_BLUE 1
#endif
#ifndef ROUTE_T2_ADAPT_MAX_US
#define ROUTE_T2_ADAPT_MAX_US 2200000U
#endif
#ifndef ROUTE_T2_ADAPT_MAX_MM
#define ROUTE_T2_ADAPT_MAX_MM 100.0f
#endif
#ifndef ROUTE_IMU_HEADING
#define ROUTE_IMU_HEADING 0
#endif
#ifndef ROUTE_IMU_WEIGHT
#define ROUTE_IMU_WEIGHT 1.0f
#endif
#include "route_edge_mapping.h"
#include "route_edge_crossing.h"
#include "route_cross_reacquire.h"
#ifndef ROUTE_CROSS_SECOND_GAP_US
#define ROUTE_CROSS_SECOND_GAP_US ROUTE_CROSS_GAP_US
#endif
#ifndef ROUTE_CROSS_FINAL_GAP_US
#define ROUTE_CROSS_FINAL_GAP_US ROUTE_CROSS_GAP_US
#endif
#ifndef ROUTE_PARTIAL_MIN_HOLD_US
#define ROUTE_PARTIAL_MIN_HOLD_US 0U
#endif
#ifndef ROUTE_CROSS_BIAS_DPS
#define ROUTE_CROSS_BIAS_DPS 35.0f
#endif
/* Optional route-only branch/crossing settings. Zero cap leaves the
 * original adaptive base speed unchanged; default steering mix is unchanged. */
#ifndef ROUTE_CROSS_BASE_CAP_DPS
#define ROUTE_CROSS_BASE_CAP_DPS 0
#endif
#ifndef ROUTE_CROSS_PID_BLEND
#define ROUTE_CROSS_PID_BLEND 0.25f
#endif
#ifndef ROUTE_T2_BRANCH_BIAS_DPS
#define ROUTE_T2_BRANCH_BIAS_DPS 0.0f
#endif
#ifndef ROUTE_T2_BRANCH_MAX_US
#define ROUTE_T2_BRANCH_MAX_US 600000U
#endif
#ifndef ROUTE_T2_BRANCH_MAX_MM
#define ROUTE_T2_BRANCH_MAX_MM 80.0f
#endif
#ifndef ROUTE_RECOVERY_OPPOSITE_REJOIN
#define ROUTE_RECOVERY_OPPOSITE_REJOIN 0
#endif
#ifndef ROUTE_CROSS_TIMEOUT_US
#define ROUTE_CROSS_TIMEOUT_US 1500000U
#endif
#ifndef ROUTE_CROSS_MAX_MM
#define ROUTE_CROSS_MAX_MM 100.0f
#endif
#ifndef ROUTE_LAP_ARM_ON_BLUE
#define ROUTE_LAP_ARM_ON_BLUE 0
#endif
#ifndef ROUTE_LAP_MIN_MM
#define ROUTE_LAP_MIN_MM 500.0f
#endif
#ifndef ROUTE_LAP_MIN_DEG
#define ROUTE_LAP_MIN_DEG 270.0f
#endif
#ifndef ROUTE_PARTIAL_34
#define ROUTE_PARTIAL_34 0
#endif
#ifndef ROUTE_PARTIAL_BIAS_DPS
#define ROUTE_PARTIAL_BIAS_DPS 15.0f
#endif
#ifndef ROUTE_PARTIAL_MAX_US
#define ROUTE_PARTIAL_MAX_US 350000U
#endif
#ifndef ROUTE_MERGE_34
#define ROUTE_MERGE_34 0
#endif
#ifndef ROUTE_SETTLE_US
#define ROUTE_SETTLE_US 200000U
#endif
#ifndef ROUTE_SEQUENCE_EXPERIMENT
#define ROUTE_SEQUENCE_EXPERIMENT 0
#endif
#if ROUTE_SEQUENCE_EXPERIMENT
#if !defined(ROUTE_T2_US) || !defined(ROUTE_T6_US) || !defined(ROUTE_T7_US)
#error Supply experimental route timer durations explicitly
#endif
#endif
#include "kernel_cfg.h"

#include "spike/pup/motor.h"
#include "spike/pup/colorsensor.h"
#include "spike/pup/forcesensor.h"
#include "spike/hub/button.h"
#include "spike/hub/battery.h"
#include "spike/hub/display.h"
#include "spike/hub/speaker.h"
#include "spike/hub/light.h"
#include "spike/hub/imu.h"

/* ポート割り当て */
#define LEFT_COLOR_SENSOR       PBIO_PORT_ID_B
#define RIGHT_COLOR_SENSOR      PBIO_PORT_ID_D
#define START_STOP_SENSOR       PBIO_PORT_ID_C
#define LEFT_MOTOR              PBIO_PORT_ID_E
#define RIGHT_MOTOR             PBIO_PORT_ID_A

/* SPIKE Prime 45605 / 37308: LDraw body envelope, 3-stud mount.
 * Footprint estimate at a 16 mm working distance, NOT measured on this robot.
 * 14 mm nominal = 4 sigma of the central Gaussian; 12..16 mm uncertainty.
 * Keep live white/black calibration; no assumption that the actual height is 16 mm. */
#define COLOR_SENSOR_SPACING_MM   24.0
#define COLOR_SENSOR_BODY_X10_MM  236
#define COLOR_SENSOR_BODY_Y10_MM  240
#define COLOR_SENSOR_BODY_Z10_MM  232
#define COLOR_SENSOR_REFERENCE_HEIGHT_MM 16
#define COLOR_SENSOR_FOOTPRINT_MIN_MM 12
#define COLOR_SENSOR_FOOTPRINT_NOMINAL_MM 14
#define COLOR_SENSOR_FOOTPRINT_MAX_MM 16
#define COLOR_SENSOR_SAMPLE_HZ 100U
#define COLOR_LINE_WIDTH_MM 20

/* 制御タイミング */
#ifndef ROUTE_ADAPTIVE_FF_DIAGNOSTICS
#define ROUTE_ADAPTIVE_FF_DIAGNOSTICS 0
#endif
#define CONTROL_PERIOD_US       (1000000U / COLOR_SENSOR_SAMPLE_HZ)
#define CONTROL_DT_MIN_US       1000U
#define CONTROL_DT_MAX_US       50000U

/* 診断ログの出力頻度は、100Hzの制御ループより低くする */
#define DIAGNOSTIC_LOG_INTERVAL_TICKS  100U
#define RUN_LOG_CAPACITY        1800U
#define RUN_LOG_INTERVAL_TICKS  10U
#define IMU_BIAS_SAMPLES         400U
#define IMU_PERIOD_US            2500U
#define IMU_STATIONARY_DPS      5

/* Hubのモード選択ボタンを確認する周期 */
#define MENU_POLL_US            20000U

/* 校正時は、機体を低速で横断する黒いラインの上を通過させる */
#define CAL_WHITE_SAMPLES       8U
#define CAL_WHITE_MIN_REFLECT   20
#define CAL_BLACK_RATIO         0.85f
#define CAL_WHITE_AFTER_SAMPLES 8U
#define CAL_MIN_BLACK_SAMPLES   2U
#define CAL_MIN_CONTRAST        12.0f
#define CAL_SPEED               60
#define CAL_MIN_SPEED           35
#define CAL_MAX_SPEED           80
#define CAL_SYNC_GAIN           1
#define CAL_SYNC_LIMIT          15
#define CAL_MAX_TRAVEL_DEG      540
#define CAL_TIMEOUT_US          12000000U
#define CAL_STALL_IGNORE_US     500000U

/* フォースセンサーの短押し判定とプログラム終了判定 */
#define FORCE_PRESS_DEBOUNCE_US 120000U
#define FORCE_LONG_PRESS_US     5000000U

/* PIDゲインは演習プログラムの初期値を引き継ぐ */
#define KP                      1.0f
#define KP_TURN                 1.6f
#define KI                      0.1f
#define KD                      0.1f
#define I_TERM_LIMIT            20.0f
#define DERIVATIVE_FILTER_TAU_S 0.025f

/* 左右車輪の速度を適応調整する範囲 [deg/s] */
#ifndef BASE_SPEED_STRAIGHT
#define BASE_SPEED_STRAIGHT     185
#endif
#ifndef BASE_SPEED_TURN
#define BASE_SPEED_TURN         100
#endif
#define SLOWDOWN_ERROR          55.0f
#define ODOM_CURVATURE_FULL     2.5f
#define ODOM_CURVATURE_KP_FULL  2.0f
#define LINE_TURN_PREVIEW_FULL  900.0f
#define LINE_TURN_PREVIEW_SLOWDOWN 15
#define MIN_WHEEL_SPEED         30
#ifndef MAX_WHEEL_SPEED
#define MAX_WHEEL_SPEED         225
#endif
#define MAX_STEERING            100.0f

/* 差動二輪オドメトリの機体寸法：M_S6の構成値 */
#define ODOM_PI                  3.14159265f
#define WHEEL_DIAMETER_MM        88.0f
#define WHEEL_TRACK_MM           144.0f
#define ODOM_RAD_TO_DEG          57.2957795f
#define ODOM_YAW_RATE_THRESHOLD  3.0f
#define ODOM_YAW_RATE_FULL       60.0f
#define RECOVERY_BIAS           18.0f
/* Use confirmed boundary observations to retain the likely side of the line. */
#define RECOVERY_INITIAL_BIAS_US 1200000U
/* Recovery manoeuvre stages: brake, historical-side pivot, short backtrack,
 * then a wider opposite-side pivot within the existing 3 second bound. */
#define RECOVERY_BRAKE_US        150000U
/* Mild loss: retain forward movement while steering back toward the boundary.
 * Enter hard search only after this short, bounded attempt fails. */
#define RECOVERY_SOFT_US         400000U
#define RECOVERY_SOFT_SPEED      65
#define RECOVERY_SOFT_TURN       35
#define RECOVERY_SOFT_MAX_MM     35.0f
#define RECOVERY_REJOIN_RAMP_US  600000U
#define RECOVERY_REJOIN_SPEED    65
/* Distinguish fresh boundary history from old unrelated observations. */
#define RECOVERY_HISTORY_US      500000U
#define LINE_SIDE_MIN_CONTRAST   25.0f
#define LINE_SIDE_OBSERVE_TICKS  3U
#define LINE_SIDE_MAX_MM         30.0f
#define LINE_SIDE_MAX_HEADING_DEG 15.0f
#define LINE_SIDE_SOFT_CONFIDENCE 35.0f
#define LINE_SIDE_SCAN_CONFIDENCE 20.0f
#define LINE_TRANSITION_HOLD_TICKS 15U
#define UNCERTAIN_BASE_SPEED     75
#define RECOVERY_PIVOT_END_US    1150000U
#define RECOVERY_BACK_END_US     1650000U
#define RECOVERY_PIVOT_DPS       40
#define RECOVERY_BACK_DPS        40
#define RECOVERY_BACK_MAX_MM     30.0f
#define STEERING_SLEW_DPS2      1200.0f
/* Blue junction marks identify the branch to take. The assist is bounded
 * by encoder distance and follows the sensor that sees the blue connector. */
#ifndef BLUE_BRANCH_STEER_DPS
#define BLUE_BRANCH_STEER_DPS 55.0f
#endif
#ifndef BLUE_BRANCH_ASSIST_MM
#define BLUE_BRANCH_ASSIST_MM 120.0f
#endif
/* Host-only A/B parameter for the right small-loop exit. Production default
 * preserves the currently tested 250 mm assist until a better candidate passes. */
#ifndef BLUE_BRANCH_RIGHT_EXIT_ASSIST_MM
#define BLUE_BRANCH_RIGHT_EXIT_ASSIST_MM 250.0f
#endif
#ifndef BLUE_BRANCH_LEFT_EXIT_ASSIST_MM
#define BLUE_BRANCH_LEFT_EXIT_ASSIST_MM 120.0f
#endif
#ifndef BLUE_BRANCH_LEFT_EXIT_POLARITY
#define BLUE_BRANCH_LEFT_EXIT_POLARITY 1.0f
#endif
#ifndef BLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG
#define BLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG 23.0f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_POLARITY
#define BLUE_BRANCH_RIGHT_EXIT_POLARITY 1.0f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_STEER_DPS
#define BLUE_BRANCH_RIGHT_EXIT_STEER_DPS 55.0f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG
#define BLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG 23.0f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_HEADING_KP
#define BLUE_BRANCH_RIGHT_EXIT_HEADING_KP 80.0f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND
#define BLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND 0.75f
#endif
#ifndef BLUE_BRANCH_RIGHT_EXIT_EVENT_LOCKOUT
#define BLUE_BRANCH_RIGHT_EXIT_EVENT_LOCKOUT 0
#endif
/* Host-only A/B: disable the sixth right-route blue assist near marker 8. */
#ifndef BLUE_BRANCH_RIGHT_EVENT6_DISABLE_STEER
#define BLUE_BRANCH_RIGHT_EVENT6_DISABLE_STEER 0
#endif
#ifndef BLUE_BRANCH_LEFT_EVENT6_DISABLE_STEER
#define BLUE_BRANCH_LEFT_EVENT6_DISABLE_STEER 0
#endif
/* Host-only A/B: suppress repeated small-loop assists at events 4 and 5. */
#ifndef BLUE_BRANCH_REPEAT_EVENT45_DISABLE_STEER
#define BLUE_BRANCH_REPEAT_EVENT45_DISABLE_STEER 0
#endif
#ifndef BLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER
#define BLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER 0
#endif
/* Host A/B: switch to the opposite line boundary after the first exit cue.
 * 99999 mm disables the experiment. */
#ifndef BLUE_BRANCH_EXIT_BOUNDARY_SWAP_MM
#define BLUE_BRANCH_EXIT_BOUNDARY_SWAP_MM 99999.0f
#endif
#ifndef BLUE_BRANCH_EXIT_SWAP_ON_OPPOSITE
#define BLUE_BRANCH_EXIT_SWAP_ON_OPPOSITE 0
#endif
#define BLUE_BRANCH_REARM_MM 180.0f
/* 正規化反射光の状態判定しきい値（黒=0、白=100） */
#define LINE_DARK_THRESHOLD      45.0f
#define LINE_WHITE_THRESHOLD     70.0f

/* Host A/B experiments may override the sign; production default remains +1. */
#ifndef LINE_STEERING_POLARITY
#define LINE_STEERING_POLARITY 1.0f
#endif
/* Suppress brief reflections/shadows without changing black/white calibration. */
#define REFLECTION_FILTER_TAU_S  0.015f
#define LINE_LOSS_CONFIRM_TICKS  15U
#define RECOVERY_MAX_MM          120.0f
#define RECOVERY_MAX_US          3000000U
#define RECOVERY_CONFIRM_TICKS   3U
#define LINE_CENTER_DEADBAND     4.0f
#define LINE_BOTH_DARK_MAX_SPEED 65
#ifndef LINE_TRANSITION_MAX_SPEED
#define LINE_TRANSITION_MAX_SPEED 95
#endif

typedef enum {
    MODE_L_COURSE = 0,
    MODE_CALIBRATION = 1,
    MODE_EXPORT_DATA = 2,
    MODE_R_COURSE,
    MODE_BATTERY,
    MODE_EXIT
} app_mode_t;

typedef enum {
    FORCE_PRESS_NONE = 0,
    FORCE_PRESS_SHORT,
    FORCE_PRESS_LONG
} force_press_event_t;

typedef struct {
    bool active;
    uint32_t start_hrt;
    uint32_t last_duration_us;
} force_press_state_t;

typedef enum {
    RUN_END_NONE = 0,
    RUN_END_RUNNING,
    RUN_END_FORCE_SENSOR,
    RUN_END_PROGRAM_EXIT,
    RUN_END_COLOR_SENSOR_ERROR,
    RUN_END_MOTOR_ERROR,
    RUN_END_CONTROL_ERROR,
    RUN_END_LINE_LOST,
    RUN_END_RED_GOAL,
    RUN_END_GOAL_TIMEOUT
} run_end_reason_t;

typedef enum {
    RUN_ERROR_NONE = 0,
    RUN_ERROR_COLOR_SENSOR_INVALID,
    RUN_ERROR_MOTOR_COMMAND,
    RUN_ERROR_FORCE_SENSOR_SHORT_PRESS,
    RUN_ERROR_CONTROL_CLOCK
} run_error_code_t;

typedef enum {
    CAL_SEEK_BLACK = 0,
    CAL_MEASURE_BLACK,
    CAL_SEEK_WHITE_AFTER,
    CAL_DONE
} calibration_phase_t;

typedef enum {
    CAL_RESULT_OK = 0,
    CAL_RESULT_FAILED,
    CAL_RESULT_CANCELLED,
    CAL_RESULT_EXIT
} calibration_result_t;

typedef struct {
    calibration_phase_t phase;
    float white_before;
    float threshold;
    float black_sum;
    uint16_t black_samples;
    float white_after_sum;
    uint16_t white_after_samples;
} sensor_crossing_t;

typedef struct {
    float white_left;
    float black_left;
    float white_right;
    float black_right;
    bool valid;
} line_calibration_t;

typedef enum {
    LINE_STATE_BOTH_WHITE = 0,
    LINE_STATE_LEFT_EDGE,
    LINE_STATE_RIGHT_EDGE,
    LINE_STATE_BOTH_DARK,
    LINE_STATE_TRANSITION,
    LINE_STATE_INVALID
} line_state_t;

typedef enum {
    MOTION_STATE_STRAIGHT = 0,
    MOTION_STATE_TURNING_LEFT,
    MOTION_STATE_TURNING_RIGHT
} motion_state_t;

typedef enum {
    COLOR_CLASS_UNKNOWN = 0,
    COLOR_CLASS_BLACK,
    COLOR_CLASS_WHITE,
    COLOR_CLASS_RED,
    COLOR_CLASS_YELLOW,
    COLOR_CLASS_GREEN,
    COLOR_CLASS_BLUE,
    COLOR_CLASS_OTHER
} color_class_t;

typedef struct {
    float h_deg;
    float s_pct;
    float v_pct;
    color_class_t color;
} color_features_t;

typedef struct {
    pup_color_rgb_t rgb;
    int32_t reflection;
} color_sample_t;

static color_features_t rgb_to_color_features(const pup_color_rgb_t *rgb, float normalized_reflection);

typedef struct {
    int32_t previous_left_count;
    int32_t previous_right_count;
    float x_mm;
    float y_mm;
    float heading_rad;
    float distance_mm;
    float linear_speed_mm_s;
    float encoder_yaw_rate_deg_s;
    float curvature_per_m;
    int32_t measured_left_dps;
    int32_t measured_right_dps;
    bool initialized;
} odometry_t;

/* 1サンプル分の走行記録。浮動小数点値は出力時の扱いを簡単にするため
 * 所定の倍率を掛けた整数として保持する。 */
/* Natural alignment: wide fields first, then 16-bit and byte fields.
 * Raw reflectance and color labels are reconstructed from stored RGB on export. */
typedef struct {
    uint32_t elapsed_ms;
    uint32_t actual_dt_us;
    uint32_t imu_samples;
    uint32_t imu_tick_overruns;
    int32_t line_error_x10;
    int32_t odom_x_mm;
    int32_t odom_y_mm;
    int32_t odom_distance_mm;
    int32_t left_count_deg;
    int32_t right_count_deg;
    int32_t imu_yaw_x10;
    uint16_t rgb_left_r;
    uint16_t rgb_left_g;
    uint16_t rgb_left_b;
    uint16_t rgb_right_r;
    uint16_t rgb_right_g;
    uint16_t rgb_right_b;
    uint16_t imu_dt_us;
    uint16_t imu_max_dt_us;
    int16_t normalized_left_x10;
    int16_t normalized_right_x10;
    int16_t steering_x10;
    int16_t motor_left;
    int16_t motor_right;
    int16_t odom_heading_x10;
    int16_t encoder_yaw_x10;
    int16_t curvature_x1000;
    int16_t speed_mm_s;
    int16_t measured_left_dps;
    int16_t measured_right_dps;
    int16_t p_x10;
    int16_t i_x10;
    int16_t d_x10;
    int16_t imu_gyro_x_x10;
    int16_t imu_gyro_y_x10;
    int16_t imu_gyro_z_x10;
    int16_t imu_accel_x;
    int16_t imu_accel_y;
    int16_t imu_accel_z;
    int16_t imu_gyro_z_bias_x100;
    uint8_t line_state;
    uint8_t motion_state;
    uint8_t recovery;
    uint8_t recovery_stage;
    int8_t line_side_estimate;
    uint8_t line_confidence;
    uint8_t imu_valid;
    uint8_t imu_bias_valid;
    /* Battery and controller state correlated with the same 10Hz CSV row.
     * Zero mV = read failure. Zero mA may be valid idle or API failure. */
    uint16_t battery_mv;
    uint16_t battery_ma;
    uint8_t route_state;
    uint8_t corner_count;
    uint8_t gain_mode;
    uint8_t corner_turning;
} run_log_record_t;

static bool latest_right_boundary = false;
static bool latest_field_mode = false;
static unsigned latest_crossing_count = 0U;
static unsigned latest_crossing_mask = 0U;
static int32_t latest_goal_advance_mmx10 = 0;
static uint32_t latest_goal_advance_ms = 0U;
static bool imu_available = false;
static volatile uint32_t control_tick_overruns = 0;
/* Owned by the 400 Hz task, except for short atomic Main snapshots/resets. */
typedef struct {
    float gyro[3];
    float yaw_deg;
    float z_bias_dps;
    float bias_sum;
    uint32_t samples;
    uint32_t bias_samples;
    uint32_t last_sample_hrt;
    volatile uint32_t overruns;
    uint16_t dt_us;
    uint16_t max_dt_us;
    bool bias_valid;
    bool running;
    bool stationary;
} imu_estimator_t;
static imu_estimator_t imu_estimator = {0};
/* 実機で成功した校正値を初期値として使用する。
 * 起動後に校正を行わなくても、この値でライントレースを開始できる。
 * 値は2026-11-26の実測成功値（反射光スケール）：
 * 左B 白82.4/黒26.4、右D 白72.1/黒21.1。 */
static line_calibration_t saved_calibration = {
    .white_left = 82.4f,
    .black_left = 26.4f,
    .white_right = 72.1f,
    .black_right = 21.1f,
    .valid = true
};
static run_log_record_t run_log[RUN_LOG_CAPACITY];
static uint32_t run_log_count = 0;
/* 0 = all, 1..N = 100-row pages. Retained after USB failure. */
static unsigned export_resume_page;
/* Resume at the first possibly incomplete row. Keep all samples in RAM. */
static uint32_t export_resume_row;
static bool export_resume_valid;
#define EXPORT_PAGE_ROWS 100U
static uint32_t run_log_write_index = 0;
static uint32_t run_log_total_samples = 0;
static uint32_t run_log_overwritten = 0;
static bool latest_run_valid = false;

static force_press_event_t update_force_press(
    force_press_state_t *state,
    bool touched,
    uint32_t now_hrt);
static uint32_t latest_run_start_hrt = 0;
static uint32_t latest_run_end_hrt = 0;
static run_end_reason_t latest_run_end_reason = RUN_END_NONE;
static run_error_code_t latest_run_error_code = RUN_ERROR_NONE;
static uint32_t latest_run_error_elapsed_ms = 0;
static int32_t latest_run_error_left = 0;
static int32_t latest_run_error_right = 0;
static uint32_t latest_force_press_duration_ms = 0;
static int line_status_light_state = -1;

/* 浮動小数点値を指定範囲内に収める */
static float clamp_float(float value, float lower, float upper)
{
    if (value < lower) {
        return lower;
    }
    if (value > upper) {
        return upper;
    }
    return value;
}

static int16_t log_i16(float value)
{
    if (value > 32767.0f) {
        return 32767;
    }
    if (value < -32768.0f) {
        return -32768;
    }
    return (int16_t)value;
}

static void clear_latest_run_log(void)
{
    run_log_count = 0;
    export_resume_page = 0; export_resume_row=0; export_resume_valid=false;
    run_log_write_index = 0;
    run_log_total_samples = 0;
    run_log_overwritten = 0;
    latest_run_valid = false;
    latest_run_start_hrt = 0;
    latest_run_end_hrt = 0;
    latest_run_end_reason = RUN_END_NONE;
    latest_field_mode = false;
    latest_crossing_count = 0U;
    latest_crossing_mask = 0U;
    latest_goal_advance_mmx10 = 0;
    latest_goal_advance_ms = 0U;
}

static void append_run_log(
    uint32_t now_hrt,
    uint32_t run_start_hrt,
    const pup_color_rgb_t *rgb_left,
    const pup_color_rgb_t *rgb_right,
    float normalized_left,
    float normalized_right,
    float line_error,
    float steering,
    int32_t motor_left,
    int32_t motor_right,
    const odometry_t *odometry,
    line_state_t line_state,
    motion_state_t motion_state, float p, float i, float d, uint32_t actual_dt_us, bool recovery,
    const float gyro[3], const float accel[3], bool imu_valid,
    float imu_yaw_deg, float imu_bias_z_dps, bool imu_bias_valid,
    uint32_t imu_samples, uint16_t imu_dt_us, uint16_t imu_max_dt_us,
    uint32_t imu_tick_overruns, uint8_t recovery_stage,
    int line_side_estimate, float line_confidence)
{
    run_log_record_t *record = &run_log[run_log_write_index];

    record->elapsed_ms = (uint32_t)(now_hrt - run_start_hrt) / 1000U;
    record->rgb_left_r = rgb_left->r;
    record->rgb_left_g = rgb_left->g;
    record->rgb_left_b = rgb_left->b;
    record->rgb_right_r = rgb_right->r;
    record->rgb_right_g = rgb_right->g;
    record->rgb_right_b = rgb_right->b;
    record->normalized_left_x10 = log_i16(normalized_left * 10.0f);
    record->normalized_right_x10 = log_i16(normalized_right * 10.0f);
    record->line_error_x10 = (int32_t)(line_error * 10.0f);
    record->steering_x10 = log_i16(steering * 10.0f);
    record->motor_left = log_i16((float)motor_left);
    record->motor_right = log_i16((float)motor_right);
    record->odom_x_mm = (int32_t)odometry->x_mm;
    record->odom_y_mm = (int32_t)odometry->y_mm;
    record->odom_distance_mm = (int32_t)odometry->distance_mm;
    record->odom_heading_x10 =
        log_i16(odometry->heading_rad * ODOM_RAD_TO_DEG * 10.0f);
    record->encoder_yaw_x10 =
        log_i16(odometry->encoder_yaw_rate_deg_s * 10.0f);
    record->curvature_x1000 = log_i16(odometry->curvature_per_m * 1000.0f);
    record->speed_mm_s = log_i16(odometry->linear_speed_mm_s);
    record->line_state = (uint8_t)line_state;
    record->motion_state = (uint8_t)motion_state;
    record->measured_left_dps = log_i16((float)odometry->measured_left_dps);
    record->measured_right_dps = log_i16((float)odometry->measured_right_dps);
    record->left_count_deg = odometry->previous_left_count;
    record->right_count_deg = odometry->previous_right_count;
    record->p_x10 = log_i16(p * 10.0f);
    record->i_x10 = log_i16(i * 10.0f);
    record->d_x10 = log_i16(d * 10.0f);
    record->actual_dt_us = actual_dt_us;
    record->recovery = recovery ? 1U : 0U;
    record->recovery_stage = recovery_stage;
    record->line_side_estimate = (int8_t)line_side_estimate;
    record->line_confidence = (uint8_t)clamp_float(
        line_confidence, 0.0f, 100.0f);
    record->imu_gyro_x_x10 = log_i16(gyro[0] * 10.0f);
    record->imu_gyro_y_x10 = log_i16(gyro[1] * 10.0f);
    record->imu_gyro_z_x10 = log_i16(gyro[2] * 10.0f);
    record->imu_accel_x = log_i16(accel[0]);
    record->imu_accel_y = log_i16(accel[1]);
    record->imu_accel_z = log_i16(accel[2]);
    record->imu_valid = imu_valid ? 1U : 0U;
    record->imu_yaw_x10 = (int32_t)(imu_yaw_deg * 10.0f);
    record->imu_gyro_z_bias_x100 = log_i16(imu_bias_z_dps * 100.0f);
    record->imu_bias_valid = imu_bias_valid ? 1U : 0U;
    record->imu_samples = imu_samples;
    record->imu_dt_us = imu_dt_us;
    record->imu_max_dt_us = imu_max_dt_us;
    record->imu_tick_overruns = imu_tick_overruns;

    run_log_write_index++;
    if (run_log_write_index >= RUN_LOG_CAPACITY) {
        run_log_write_index = 0;
    }

    if (run_log_count < RUN_LOG_CAPACITY) {
        run_log_count++;
    } else {
        run_log_overwritten++;
    }
    run_log_total_samples++;
}

static const char *run_end_reason_name(run_end_reason_t reason)
{
    switch (reason) {
    case RUN_END_RUNNING:            return "RUNNING";
    case RUN_END_FORCE_SENSOR:       return "FORCE_SENSOR";
    case RUN_END_PROGRAM_EXIT:       return "PROGRAM_EXIT";
    case RUN_END_COLOR_SENSOR_ERROR: return "COLOR_SENSOR_ERROR";
    case RUN_END_MOTOR_ERROR:        return "MOTOR_ERROR";
    case RUN_END_CONTROL_ERROR:      return "CONTROL_ERROR";
    case RUN_END_LINE_LOST:           return "LINE_LOST";
    case RUN_END_RED_GOAL:            return "RED_GOAL";
    case RUN_END_GOAL_TIMEOUT:        return "GOAL_TIMEOUT";
    case RUN_END_NONE:
    default:                         return "NONE";
    }
}

static const char *run_error_code_name(run_error_code_t code)
{
    switch (code) {
    case RUN_ERROR_COLOR_SENSOR_INVALID: return "COLOR_SENSOR_INVALID";
    case RUN_ERROR_MOTOR_COMMAND:        return "MOTOR_COMMAND_FAILED";
    case RUN_ERROR_FORCE_SENSOR_SHORT_PRESS: return "FORCE_SENSOR_SHORT_PRESS";
    case RUN_ERROR_CONTROL_CLOCK: return "CONTROL_CLOCK";
    case RUN_ERROR_NONE:
    default:                             return "NONE";
    }
}

/* CDLのcSerialPort[1]はSerialPortUSB1（LogTaskと同じPybricks USB CDC）。
 * serial_wri_dat()は1始まりなので、この接続先はポートID 2。 */
#define PID_V2_CSV_USB_PORT_ID 2

/* USB CDCへ直接出力する。syslog用のLogTaskとは別経路でCSVを送る。 */
#include "usb_export_transport.h"
static bool csv_write_ok = true;
static pup_device_t *export_force;
static unsigned export_selected_page;
static bool export_cancelled(void)
{
    hub_button_t pressed = 0;
    return (hub_button_is_pressed(&pressed)==PBIO_SUCCESS && (pressed & HUB_BUTTON_CENTER)) ||
        (export_force && pup_force_sensor_touched(export_force));
}
/* Export runs in the menu task only; static storage avoids extra task stack use. */
static char csv_format_buffer[1024];

static bool usb_printf(const char *format, ...)
{
    if (!csv_write_ok) return false;
    char *buffer = csv_format_buffer;
    va_list args;
    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(csv_format_buffer), format, args);
    va_end(args);

    if (length < 0 || (size_t)length >= sizeof(csv_format_buffer)) {
        csv_write_ok = false;usb_export_error=USB_E_FORMAT;
        return false;
    }

    size_t sent = 0;
    /* USB CDC backpressure mitigation: short writes, yielding between chunks.
       No control-loop writes; retain the existing CSV schema. */
    while (sent < (size_t)length) {
        size_t chunk = (size_t)length - sent;
        if(chunk > USB_EXPORT_CHUNK)chunk = USB_EXPORT_CHUNK;
        ER_UINT result = usb_export_write(buffer+sent,(uint_t)chunk,export_cancelled);
        if (result <= 0 || (size_t)result > chunk) {
            csv_write_ok = false;
            return false;
        }
        sent += (size_t)result;
        dly_tsk(2000U);
    }
    return true;
}

/* 走行終了後に、校正値・直前の走行ログをCSV形式でUSBへ出力する。
 * この処理は周期制御を停止した通常タスク上で実行する。 */
static bool export_pause(force_press_state_t *state, pup_device_t *sensor)
{
    (void)state;(void)sensor;
    if(export_cancelled()){csv_write_ok=false;usb_export_error=USB_E_CANCEL;}
    return false; /* USB cancel always returns to menu, never exits the app. */
}

static bool export_latest_data(pup_device_t *sensor)
{
    force_press_state_t press = {0};
    export_force=sensor;
    csv_write_ok = true;
    const uint32_t total=latest_run_valid?run_log_count:0U;
    const bool resume=export_selected_page==UINT32_MAX;
    uint32_t begin=resume?export_resume_row:export_selected_page?(export_selected_page-1U)*EXPORT_PAGE_ROWS:0U;
    if(begin>total)begin=total;
    uint32_t end=export_selected_page?begin+EXPORT_PAGE_ROWS:total;
    if(end>total)end=total;
    export_resume_page=begin/EXPORT_PAGE_ROWS+1U;
    export_resume_row=begin;export_resume_valid=begin<total;
    if(!usb_export_begin(export_cancelled)){csv_write_ok=false;return false;}
    usb_printf("\r\n# PID_LINE_TRACER_V2_EXPORT,9\r\n");
    usb_printf("# IMU,valid=%u,gyro_unit=deg_per_s_x10,accel_unit=mm_per_s2,axes=hub_xyz\r\n",
               imu_available ? 1U : 0U);
    usb_printf("# YAW,source=gyro_z_integrated,rate_hz=400,log_hz=10,relative_at_run_start=0,bias_samples=400\r\n");
    usb_printf("# CALIBRATION,valid=%d,white_left_x10=%ld,black_left_x10=%ld,"
           "white_right_x10=%ld,black_right_x10=%ld\r\n",
           saved_calibration.valid ? 1 : 0,
           (long)(saved_calibration.white_left * 10.0f),
           (long)(saved_calibration.black_left * 10.0f),
           (long)(saved_calibration.white_right * 10.0f),
           (long)(saved_calibration.black_right * 10.0f));
    if (export_pause(&press, sensor)) return true;
    usb_printf("# SETTINGS,wheel_diameter_mm=%d,wheel_track_mm=%d,"
           "kp_x1000=%ld,ki_x1000=%ld,kd_x1000=%ld\r\n",
           (int)WHEEL_DIAMETER_MM, (int)WHEEL_TRACK_MM,
           (long)(KP * 1000.0f), (long)(KI * 1000.0f), (long)(KD * 1000.0f));
    usb_printf("# SENSOR_MODEL,sensor_spacing_x10_mm=%d,body_x10_mm=%d/%d/%d,ref_height_mm=%d,footprint_mm=%d/%d/%d,sample_hz=%u,line_width_mm=%d\r\n",
           (int)(COLOR_SENSOR_SPACING_MM*10), COLOR_SENSOR_BODY_X10_MM,
           COLOR_SENSOR_BODY_Y10_MM, COLOR_SENSOR_BODY_Z10_MM,
           COLOR_SENSOR_REFERENCE_HEIGHT_MM, COLOR_SENSOR_FOOTPRINT_MIN_MM,
           COLOR_SENSOR_FOOTPRINT_NOMINAL_MM, COLOR_SENSOR_FOOTPRINT_MAX_MM,
           COLOR_SENSOR_SAMPLE_HZ, COLOR_LINE_WIDTH_MM);
    usb_printf("# RUN,valid=%d,total_samples=%lu,stored_samples=%lu,"
           "overwritten_samples=%lu,duration_ms=%lu,end_reason=%s\r\n",
           latest_run_valid ? 1 : 0,
           (unsigned long)run_log_total_samples,
           (unsigned long)run_log_count,
           (unsigned long)run_log_overwritten,
           (unsigned long)(latest_run_valid ?
               (latest_run_end_hrt - latest_run_start_hrt) / 1000U : 0U),
           run_end_reason_name(latest_run_end_reason));
    if (export_pause(&press, sensor)) return true;
    usb_printf("# RUN_DIAGNOSTIC,code=%s,error_elapsed_ms=%lu,"
           "detail_left=%ld,detail_right=%ld,force_press_ms=%lu\r\n",
           run_error_code_name(latest_run_error_code),
           (unsigned long)latest_run_error_elapsed_ms,
           (long)latest_run_error_left, (long)latest_run_error_right,
           (unsigned long)latest_force_press_duration_ms);
    usb_printf("# CONTROL,FEEDBACK_ONLY,log_nominal_hz=10,capacity=1800\r\n");
    usb_printf("# STRATEGY,field_v10=edge-align-soft,usb_chunk_bytes=32,usb_worker=1,usb_drain=1,usb_resume_row=1\r\n");
    usb_printf("# GAIN_SCHEDULE,straight=850/55/55,final_straight=1000/75/80,large_arc=1500/80/100,turn_cross=1600/80/100,small_arc=1500/70/90,scale=1000,forward_mm=80\r\n");
    usb_printf("# POWER_DIAGNOSTIC,log_hz=10,export=after_run,voltage_unit=mV,current_unit=mA,zero_voltage=unavailable,zero_current=idle_or_unavailable\r\n");
    usb_printf("# BOUNDARY,%s\r\n", latest_right_boundary ? "RIGHT" : "LEFT");
    usb_printf("# ROUTE_FIELD,mode=%s,crossings_confirmed=%u,crossing_event_mask=%u,goal_advance_mmx10=%ld,goal_advance_ms=%lu\r\n",
        latest_field_mode ? (latest_right_boundary ? "R" : "L") : "OFF", latest_crossing_count, latest_crossing_mask,
        (long)latest_goal_advance_mmx10, (unsigned long)latest_goal_advance_ms);
    usb_printf("# LINE_STATE,0=BOTH_WHITE,1=B_DARK,2=D_DARK,3=BOTH_DARK,4=TRANSITION\r\n");
    usb_printf("# MOTION_STATE,0=STRAIGHT,1=TURNING_LEFT,2=TURNING_RIGHT\r\n");
    usb_printf("# COLOR_CLASS,0=UNKNOWN,1=BLACK,2=WHITE,3=RED,4=YELLOW,5=GREEN,6=BLUE,7=OTHER\r\n");
    usb_printf("# RGB_PIPELINE,source=RGB_I,reflectance=sum_rgb*100/3072,hsv=software_from_same_rgb\r\n");
    if (export_pause(&press, sensor)) return true;
    usb_printf("# EXPORT_RANGE,start_row=%lu,end_row_exclusive=%lu,total=%lu\r\n",(unsigned long)begin,(unsigned long)end,(unsigned long)total);
    usb_printf("DATA_BEGIN\r\n");
    usb_printf("elapsed_ms,raw_left,raw_right,rgb_left_r,rgb_left_g,rgb_left_b,rgb_right_r,rgb_right_g,rgb_right_b,color_left,color_right,norm_left_x10,norm_right_x10,"
           "line_state,motion_state,error_x10,steering_x10,motor_left,motor_right,"
           "odom_x_mm,odom_y_mm,odom_distance_mm,odom_heading_x10,"
           "encoder_yaw_x10,curvature_x1000,speed_mm_s,measured_left_dps,measured_right_dps,left_count_deg,right_count_deg,p_x10,i_x10,d_x10,actual_dt_us,recovery,");
    usb_printf("imu_gyro_x_x10,imu_gyro_y_x10,imu_gyro_z_x10,imu_accel_x,imu_accel_y,imu_accel_z,imu_valid,");
    usb_printf("imu_yaw_x10,imu_gyro_z_bias_x100,imu_bias_valid,imu_samples,imu_dt_us,imu_max_dt_us,imu_tick_overruns,recovery_stage,line_side_estimate,line_confidence,hsv_left_h_x10,hsv_left_s_x10,hsv_left_v_x10,hsv_right_h_x10,hsv_right_s_x10,hsv_right_v_x10,battery_mv,battery_ma,route_state,corner_count,gain_mode,corner_turning\r\n");
    if (export_pause(&press, sensor)) return true;
    if (latest_run_valid) {
        uint32_t oldest = run_log_count == RUN_LOG_CAPACITY ? run_log_write_index : 0U;
        for (uint32_t i = begin; i < end; ++i) {
            export_resume_page=i/EXPORT_PAGE_ROWS+1U;
            export_resume_row=i;
            const run_log_record_t *r = &run_log[(oldest + i) % RUN_LOG_CAPACITY];
            const pup_color_rgb_t rgb_left = {
                r->rgb_left_r, r->rgb_left_g, r->rgb_left_b
            };
            const pup_color_rgb_t rgb_right = {
                r->rgb_right_r, r->rgb_right_g, r->rgb_right_b
            };
            const color_features_t hsv_left = rgb_to_color_features(
                &rgb_left, (float)r->normalized_left_x10 / 10.0f);
            const color_features_t hsv_right = rgb_to_color_features(
                &rgb_right, (float)r->normalized_right_x10 / 10.0f);
            const uint32_t raw_left = ((uint32_t)rgb_left.r +
                (uint32_t)rgb_left.g + (uint32_t)rgb_left.b) * 100U / 3072U;
            const uint32_t raw_right = ((uint32_t)rgb_right.r +
                (uint32_t)rgb_right.g + (uint32_t)rgb_right.b) * 100U / 3072U;
            usb_printf("%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u,",
                (unsigned long)r->elapsed_ms,
                (unsigned int)raw_left,
                (unsigned int)raw_right,
                (unsigned int)r->rgb_left_r,
                (unsigned int)r->rgb_left_g,
                (unsigned int)r->rgb_left_b,
                (unsigned int)r->rgb_right_r,
                (unsigned int)r->rgb_right_g,
                (unsigned int)r->rgb_right_b,
                (unsigned int)hsv_left.color,
                (unsigned int)hsv_right.color,
                (int)r->normalized_left_x10,
                (int)r->normalized_right_x10,
                (unsigned int)r->line_state,
                (unsigned int)r->motion_state);
            usb_printf("%ld,%d,%d,%d,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%ld,%ld,",
                (long)r->line_error_x10,
                (int)r->steering_x10,
                (int)r->motor_left,
                (int)r->motor_right,
                (long)r->odom_x_mm,
                (long)r->odom_y_mm,
                (long)r->odom_distance_mm,
                (int)r->odom_heading_x10,
                (int)r->encoder_yaw_x10,
                (int)r->curvature_x1000,
                (int)r->speed_mm_s,
                (int)r->measured_left_dps,
                (int)r->measured_right_dps,
                (long)r->left_count_deg,
                (long)r->right_count_deg);
            usb_printf("%d,%d,%d,%lu,%u,%d,%d,%d,%d,%d,%d,%u,%ld,%d,%u,",
                (int)r->p_x10,
                (int)r->i_x10,
                (int)r->d_x10,
                (unsigned long)r->actual_dt_us,
                (unsigned int)r->recovery,
                (int)r->imu_gyro_x_x10,
                (int)r->imu_gyro_y_x10,
                (int)r->imu_gyro_z_x10,
                (int)r->imu_accel_x,
                (int)r->imu_accel_y,
                (int)r->imu_accel_z,
                (unsigned int)r->imu_valid,
                (long)r->imu_yaw_x10,
                (int)r->imu_gyro_z_bias_x100,
                (unsigned int)r->imu_bias_valid);
            usb_printf("%lu,%u,%u,%lu,%u,%d,%u,%d,%d,%d,%d,%d,%d,",
                (unsigned long)r->imu_samples,
                (unsigned int)r->imu_dt_us,
                (unsigned int)r->imu_max_dt_us,
                (unsigned long)r->imu_tick_overruns,
                (unsigned int)r->recovery_stage,
                (int)r->line_side_estimate,
                (unsigned int)r->line_confidence,
                (int)(hsv_left.h_deg * 10.0f),
                (int)(hsv_left.s_pct * 10.0f),
                (int)(hsv_left.v_pct * 10.0f),
                (int)(hsv_right.h_deg * 10.0f),
                (int)(hsv_right.s_pct * 10.0f),
                (int)(hsv_right.v_pct * 10.0f));
            usb_printf("%u,%u,%u,%u,%u,%u\r\n",
                (unsigned)r->battery_mv,(unsigned)r->battery_ma,
                (unsigned)r->route_state,(unsigned)r->corner_count,
                (unsigned)r->gain_mode,(unsigned)r->corner_turning);
            if (!csv_write_ok) {
                hub_display_char('E');
                return false;
            }
            if (export_pause(&press, sensor)) return true;
            if(!csv_write_ok)return false;
            /* A complete row must drain before advancing the restart point.
             * USB CDC does not provide an application-level host ACK. */
            if(!usb_export_drain(export_cancelled)){csv_write_ok=false;return false;}
            if(i+1U<total)export_resume_row=i+1U;
            /* 10 rows per burst; yield for USB and the host receiver. */
            if ((i + 1U) % 10U == 0U) {
                dly_tsk(20000U);
            }
            if ((i + 1U) % 50U == 0U) {
                usb_printf("# EXPORT_PROGRESS,rows=%lu,total=%lu\r\n",
                           (unsigned long)(i + 1U),
                           (unsigned long)run_log_count);
            }
        }
    }
    if (!csv_write_ok) {
        hub_display_char('E');
        return false;
    }
    usb_printf("DATA_END\r\n# EXPORT_COMPLETE,rows=%lu\r\n",
               (unsigned long)(end-begin));
    if (!csv_write_ok) {
        hub_display_char('E');
        return false;
    }
    if(!usb_export_drain(export_cancelled)){csv_write_ok=false;return false;}
    export_resume_page=end<total?end/EXPORT_PAGE_ROWS+1U:0U;
    export_resume_row=end;export_resume_valid=end<total;
    return false;
}

static int32_t clamp_int32(int32_t value, int32_t lower, int32_t upper)
{
    if (value < lower) {
        return lower;
    }
    if (value > upper) {
        return upper;
    }
    return value;
}

static int32_t abs_int32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int32_t clamp_speed(int32_t value)
{
    return clamp_int32(value, MIN_WHEEL_SPEED, MAX_WHEEL_SPEED);
}

/* ライン偏差または旋回角速度が大きい場合に前進速度を下げる。
 * オドメトリによる速度調整は過度にならないよう控えめにする。 */
static int32_t calculate_base_speed(float abs_error, float abs_curvature)
{
    const float error_ratio =
        clamp_float(abs_error / SLOWDOWN_ERROR, 0.0f, 1.0f);
    const float curvature_ratio =
        clamp_float(abs_curvature / ODOM_CURVATURE_FULL, 0.0f, 1.0f);
    const float ratio =
        error_ratio > curvature_ratio ? error_ratio : curvature_ratio;

    return (int32_t)(
        (float)BASE_SPEED_STRAIGHT -
        ratio * (float)(BASE_SPEED_STRAIGHT - BASE_SPEED_TURN) + 0.5f
    );
}

/* 走行開始時に相対オドメトリの原点をリセットする */
static void reset_odometry(odometry_t *odometry)
{
    odometry->previous_left_count = 0;
    odometry->previous_right_count = 0;
    odometry->x_mm = 0.0f;
    odometry->y_mm = 0.0f;
    odometry->heading_rad = 0.0f;
    odometry->distance_mm = 0.0f;
    odometry->linear_speed_mm_s = 0.0f;
    odometry->encoder_yaw_rate_deg_s = 0.0f;
    odometry->curvature_per_m = 0.0f;
    odometry->initialized = false;
}

/* 差動二輪の車輪エンコーダによる相対位置推定。 */
static void update_odometry(
    odometry_t *odometry,
    pup_motor_t *motor_left,
    pup_motor_t *motor_right,
    float dt)
{
    const int32_t left_count = pup_motor_get_count(motor_left);
    const int32_t right_count = pup_motor_get_count(motor_right);

    const float mm_per_degree =
        (ODOM_PI * WHEEL_DIAMETER_MM) / 360.0f;

    odometry->measured_left_dps = pup_motor_get_speed(motor_left);
    odometry->measured_right_dps = pup_motor_get_speed(motor_right);
    const float left_speed_mm_s = (float)odometry->measured_left_dps * mm_per_degree;
    const float right_speed_mm_s = (float)odometry->measured_right_dps * mm_per_degree;

    odometry->linear_speed_mm_s =
        (left_speed_mm_s + right_speed_mm_s) * 0.5f;

    odometry->encoder_yaw_rate_deg_s =
        ((right_speed_mm_s - left_speed_mm_s) / WHEEL_TRACK_MM) *
        ODOM_RAD_TO_DEG;

    if (!odometry->initialized) {
        odometry->previous_left_count = left_count;
        odometry->previous_right_count = right_count;
        odometry->initialized = true;
        return;
    }

    const int32_t delta_left_deg =
        left_count - odometry->previous_left_count;
    const int32_t delta_right_deg =
        right_count - odometry->previous_right_count;

    odometry->previous_left_count = left_count;
    odometry->previous_right_count = right_count;

    const float delta_left_mm =
        (float)delta_left_deg * mm_per_degree;
    const float delta_right_mm =
        (float)delta_right_deg * mm_per_degree;

    const float delta_distance =
        (delta_left_mm + delta_right_mm) * 0.5f;
    const float delta_heading =
        (delta_right_mm - delta_left_mm) / WHEEL_TRACK_MM;
    const float midpoint_heading =
        odometry->heading_rad + delta_heading * 0.5f;

    odometry->x_mm += delta_distance * cosf(midpoint_heading);
    odometry->y_mm += delta_distance * sinf(midpoint_heading);
    odometry->distance_mm += delta_distance;
    odometry->heading_rad += delta_heading;

    while (odometry->heading_rad > ODOM_PI) {
        odometry->heading_rad -= 2.0f * ODOM_PI;
    }
    while (odometry->heading_rad < -ODOM_PI) {
        odometry->heading_rad += 2.0f * ODOM_PI;
    }

    const float linear_speed_m_s =
        odometry->linear_speed_mm_s / 1000.0f;

    if (fabsf(linear_speed_m_s) > 0.005f) {
        const float encoder_yaw_rad_s =
            odometry->encoder_yaw_rate_deg_s / ODOM_RAD_TO_DEG;
        odometry->curvature_per_m =
            encoder_yaw_rad_s / linear_speed_m_s;
    } else {
        odometry->curvature_per_m = 0.0f;
    }

    (void)dt;
}

/* 車輪エンコーダの旋回角速度から機体の運動状態を分類する。
 * 正の旋回角速度は左旋回、負の旋回角速度は右旋回を表す。 */
static motion_state_t classify_motion(float yaw_rate_deg_s)
{
    if (yaw_rate_deg_s > ODOM_YAW_RATE_THRESHOLD) {
        return MOTION_STATE_TURNING_LEFT;
    }
    if (yaw_rate_deg_s < -ODOM_YAW_RATE_THRESHOLD) {
        return MOTION_STATE_TURNING_RIGHT;
    }
    return MOTION_STATE_STRAIGHT;
}

static const char *line_state_name(line_state_t state)
{
    switch (state) {
    case LINE_STATE_BOTH_WHITE:   return "BOTH_WHITE";
    case LINE_STATE_LEFT_EDGE:  return "B_DARK";
    case LINE_STATE_RIGHT_EDGE: return "D_DARK";
    case LINE_STATE_BOTH_DARK:  return "BOTH_DARK";
    case LINE_STATE_TRANSITION: return "TRANSITION";
    default:                    return "UNKNOWN";
    }
}

static const char *motion_state_name(motion_state_t state)
{
    switch (state) {
    case MOTION_STATE_TURNING_LEFT:  return "LEFT";
    case MOTION_STATE_TURNING_RIGHT: return "RIGHT";
    case MOTION_STATE_STRAIGHT:
    default:                         return "STRAIGHT";
    }
}


/* Sensor state is independent of the selected route boundary. */
static line_state_t classify_line_state(float b, float d)
{
    if (b <= LINE_DARK_THRESHOLD && d <= LINE_DARK_THRESHOLD) return LINE_STATE_BOTH_DARK;
    if (b >= LINE_WHITE_THRESHOLD && d >= LINE_WHITE_THRESHOLD) return LINE_STATE_BOTH_WHITE;
    if (b <= LINE_DARK_THRESHOLD && d >= LINE_WHITE_THRESHOLD) return LINE_STATE_LEFT_EDGE;
    if (d <= LINE_DARK_THRESHOLD && b >= LINE_WHITE_THRESHOLD) return LINE_STATE_RIGHT_EDGE;
    return LINE_STATE_TRANSITION;
}

/* left boundary: B white / D dark; right boundary: B dark / D white. */
static bool correct_boundary(line_state_t state, bool right_boundary)
{
    return state == (right_boundary ? LINE_STATE_LEFT_EDGE : LINE_STATE_RIGHT_EDGE);
}

static void set_line_status_light(line_state_t state, bool right_boundary)
{
    int color_state = correct_boundary(state, right_boundary) ? 0 :
        state == LINE_STATE_BOTH_WHITE ? 1 :
        state == LINE_STATE_BOTH_DARK ? 2 :
        state == LINE_STATE_TRANSITION ? 3 : 4;
    if (line_status_light_state == color_state) return;
    switch (color_state) {
    case 0: hub_light_on_color(PBIO_COLOR_GREEN); break;
    case 1: hub_light_on_color(PBIO_COLOR_BLUE); break;
    case 2: hub_light_on_color(PBIO_COLOR_ORANGE); break;
    case 3: hub_light_on_color(PBIO_COLOR_YELLOW); break;
    default: hub_light_on_color(PBIO_COLOR_RED); break;
    }
    line_status_light_state = color_state;
}

static void clear_line_status_light(void)
{
    if (line_status_light_state != -2) {
        hub_light_off();
        line_status_light_state = -2;
    }
}

/* Hub APIから、現在押されている本体ボタンをビットマスクで取得する */
static bool read_hub_buttons(uint32_t *pressed_bits)
{
    hub_button_t pressed = 0;

    if (hub_button_is_pressed(&pressed) != PBIO_SUCCESS) {
        return false;
    }

    *pressed_bits = (uint32_t)pressed;
    return true;
}

/* フォースセンサーCの押下時間から短押し・長押しを判定する。
 * 短押しは解放時に通知し、5秒以上押し続けた場合は長押しを通知する。 */
static force_press_event_t update_force_press(
    force_press_state_t *state,
    bool touched,
    uint32_t now_hrt)
{
    if (touched) {
        if (!state->active) {
            state->active = true;
            state->start_hrt = now_hrt;
            return FORCE_PRESS_NONE;
        }

        if ((uint32_t)(now_hrt - state->start_hrt) >=
            FORCE_LONG_PRESS_US) {
            state->active = false;
            return FORCE_PRESS_LONG;
        }

        return FORCE_PRESS_NONE;
    }

    if (state->active) {
        const uint32_t duration_us =
            (uint32_t)(now_hrt - state->start_hrt);
        state->last_duration_us = duration_us;
        state->active = false;

        if (duration_us >= FORCE_LONG_PRESS_US) {
            return FORCE_PRESS_LONG;
        }
        if (duration_us >= FORCE_PRESS_DEBOUNCE_US) {
            return FORCE_PRESS_SHORT;
        }
    }

    return FORCE_PRESS_NONE;
}


static void wait_hub_buttons_released(void)
{
    const uint32_t mask =
        (uint32_t)HUB_BUTTON_LEFT |
        (uint32_t)HUB_BUTTON_CENTER |
        (uint32_t)HUB_BUTTON_RIGHT;

    while (1) {
        uint32_t pressed = 0;

        if (read_hub_buttons(&pressed) && (pressed & mask) == 0U) {
            return;
        }

        dly_tsk(MENU_POLL_US);
    }
}

/* 2つの動作モードから選択する。
 * 左ボタンでライントレース、右ボタンで校正を選び、中央ボタンで決定する。
 * ボタンの押下エッジを検出し、押しっぱなしで選択や決定が繰り返されないようにする。 */
static void show_selected_mode(app_mode_t selected)
{
    if (selected == MODE_CALIBRATION) {
        hub_display_char('C');
    } else if (selected == MODE_EXPORT_DATA) {
        hub_display_char('D');
    } else if (selected == MODE_R_COURSE) {
        hub_display_char('R');
    } else if (selected == MODE_BATTERY) {
        hub_display_char('B');
    } else {
        hub_display_char('L');
    }
}

static const char *selected_mode_name(app_mode_t selected)
{
    if (selected == MODE_CALIBRATION) {
        return "CALIBRATION";
    }
    if (selected == MODE_EXPORT_DATA) {
        return "DATA EXPORT";
    }
    if (selected == MODE_BATTERY) {
        return "BATTERY";
    }
#if ROUTE_FIELD_MODE
    return selected == MODE_R_COURSE ? "R COURSE" : "L COURSE";
#else
    return selected == MODE_R_COURSE ? "RIGHT BOUNDARY" : "LEFT BOUNDARY";
#endif
}

/* 左右ボタンでモードを選択、中央で決定。
 * L=Lコース、R=Rコース、C=校正、D=ログ出力、B=バッテリー。 */
/* バッテリー状態を指定された電圧しきい値で4段階に分類する。 */
static const char *battery_status_name(uint16_t voltage_mv)
{
    if (voltage_mv >= 8000U) return "HIGH";
    if (voltage_mv >= 7500U) return "NORMAL";
    if (voltage_mv >= 7000U) return "LOW";
    return "CHARGE";
}

/* バッテリー表示モード。
 * 数字は0.1V単位（例: 78 = 7.8V）、RGBライトは電圧帯を示す。
 * 中央ボタンでモード選択へ戻り、フォースセンサー5秒長押しで終了する。 */
static bool show_battery_mode(pup_device_t *start_stop_sensor)
{
    uint32_t previous_buttons = 0U;
    uint32_t last_update_hrt = 0U;
    force_press_state_t force_press = {0};

    clear_line_status_light();
    syslog(LOG_NOTICE,
           "PID V2: BATTERY mode; >=8.0V HIGH, >=7.5V NORMAL, >=7.0V LOW, <7.0V CHARGE");

    while (1) {
        const uint32_t now_hrt = (uint32_t)fch_hrt();
        uint32_t current_buttons = 0U;

        if (read_hub_buttons(&current_buttons)) {
            const bool center_rise =
                (current_buttons & (uint32_t)HUB_BUTTON_CENTER) != 0U &&
                (previous_buttons & (uint32_t)HUB_BUTTON_CENTER) == 0U;
            previous_buttons = current_buttons;
            if (center_rise) {
                clear_line_status_light();
                return false;
            }
        }

        const force_press_event_t force_event = update_force_press(
            &force_press,
            pup_force_sensor_touched(start_stop_sensor),
            now_hrt
        );
        if (force_event == FORCE_PRESS_LONG) {
            clear_line_status_light();
            return true;
        }

        if (last_update_hrt == 0U ||
            (uint32_t)(now_hrt - last_update_hrt) >= 500000U) {
            const uint16_t voltage_mv = hub_battery_get_voltage();
            if (voltage_mv == 0U) {
                hub_display_char('?');
                hub_light_on_color(PBIO_COLOR_RED);
                syslog(LOG_WARNING, "PID V2 BATTERY: voltage unavailable");
            } else {
                hub_display_number((int8_t)((voltage_mv + 50U) / 100U));
                if (voltage_mv >= 8000U) {
                    hub_light_on_color(PBIO_COLOR_GREEN);
                } else if (voltage_mv >= 7500U) {
                    hub_light_on_color(PBIO_COLOR_BLUE);
                } else if (voltage_mv >= 7000U) {
                    hub_light_on_color(PBIO_COLOR_YELLOW);
                } else {
                    hub_light_on_color(PBIO_COLOR_RED);
                }
                syslog(LOG_NOTICE, "PID V2 BATTERY: %u mV, %s",
                       (unsigned int)voltage_mv,
                       battery_status_name(voltage_mv));
            }
            last_update_hrt = now_hrt;
        }

        dly_tsk(50000U);
    }
}

static app_mode_t select_mode(
    pup_device_t *start_stop_sensor,
    app_mode_t initial_selection)
{
    app_mode_t selected = initial_selection;
    uint32_t previous = 0;
    force_press_state_t force_press = {0};

    clear_line_status_light();
    show_selected_mode(selected);
#if ROUTE_FIELD_MODE
    syslog(LOG_NOTICE, "PID V2: LEFT/RIGHT=SELECT L/C/D/R/B (L/R=course), CENTER=CONFIRM");
#else
    syslog(LOG_NOTICE, "PID V2: LEFT/RIGHT=SELECT L/C/D/R/B, CENTER=CONFIRM");
#endif

    wait_hub_buttons_released();

    while (1) {
        uint32_t current = 0;

        if (!read_hub_buttons(&current)) {
            dly_tsk(MENU_POLL_US);
            continue;
        }

        const force_press_event_t force_event = update_force_press(
            &force_press,
            pup_force_sensor_touched(start_stop_sensor),
            (uint32_t)fch_hrt()
        );
        if (force_event == FORCE_PRESS_LONG) {
            syslog(LOG_NOTICE,
                   "PID V2: program exit by 5-second force-sensor hold");
            return MODE_EXIT;
        }

        const bool left_rise =
            (current & (uint32_t)HUB_BUTTON_LEFT) != 0U &&
            (previous & (uint32_t)HUB_BUTTON_LEFT) == 0U;

        const bool right_rise =
            (current & (uint32_t)HUB_BUTTON_RIGHT) != 0U &&
            (previous & (uint32_t)HUB_BUTTON_RIGHT) == 0U;

        const bool center_rise =
            (current & (uint32_t)HUB_BUTTON_CENTER) != 0U &&
            (previous & (uint32_t)HUB_BUTTON_CENTER) == 0U;

        if (left_rise) {
            selected = (selected == MODE_L_COURSE)
                ? MODE_BATTERY
                : (app_mode_t)(selected - 1);
            show_selected_mode(selected);
            if (selected != MODE_EXPORT_DATA) {
                syslog(LOG_NOTICE,
                       "PID V2: mode selected %s",
                       selected_mode_name(selected));
            }
        } else if (right_rise) {
            selected = (selected == MODE_BATTERY)
                ? MODE_L_COURSE
                : (app_mode_t)(selected + 1);
            show_selected_mode(selected);
            if (selected != MODE_EXPORT_DATA) {
                syslog(LOG_NOTICE,
                       "PID V2: mode selected %s",
                       selected_mode_name(selected));
            }
        }

        previous = current;

        if (center_rise) {
            if (selected != MODE_EXPORT_DATA) {
                syslog(LOG_NOTICE,
                       "PID V2: mode confirmed %s",
                       selected_mode_name(selected));
            }
            return selected;
        }

        dly_tsk(MENU_POLL_US);
    }
}

/* バイナリセマフォを空の状態にして周期通知を開始する */
static bool start_control_clock(void)
{
    if (ini_sem(SEM_CONTROL_TICK) != E_OK) return false;
    control_tick_overruns = 0;
    if (imu_available) {
        if (ini_sem(SEM_IMU_TICK) != E_OK) return false;
        imu_estimator.last_sample_hrt = 0U;
        imu_estimator.stationary = false;
        imu_estimator.running = false;
        imu_estimator.overruns = 0U;
        if (act_tsk(IMU_TASK) != E_OK) return false;
        if (sta_cyc(CYC_IMU_TICK) != E_OK) {
            ter_tsk(IMU_TASK);
            return false;
        }
    }
    if (sta_cyc(CYC_CONTROL_TICK) != E_OK) {
        if (imu_available) {
            stp_cyc(CYC_IMU_TICK);
            ter_tsk(IMU_TASK);
        }
        return false;
    }
    return true;
}

/* Stop all periodic sources before returning to menu; terminate the
 * blocked IMU task so repeated calibration/runs can restart it cleanly. */
static void stop_control_clock(void)
{
    stp_cyc(CYC_CONTROL_TICK);
    if (imu_available) {
        stp_cyc(CYC_IMU_TICK);
        ter_tsk(IMU_TASK);
        ini_sem(SEM_IMU_TICK);
    }
    ini_sem(SEM_CONTROL_TICK);
}

/* 周期ハンドラ内では通知だけを行う。
 * センサー取得やモーター操作は、後で通常タスクコンテキストのMainが実行する。 */
void control_tick_handler(intptr_t exinf)
{
    if (isig_sem(SEM_CONTROL_TICK) != E_OK) {
        control_tick_overruns++;
    }
}

void imu_tick_handler(intptr_t exinf)
{
    (void)exinf;
    if (isig_sem(SEM_IMU_TICK) != E_OK) {
        imu_estimator.overruns++;
    }
}

/* At 2.5 ms periods, read cached driver gyro samples without I2C calls.
 * CPU locks only protect the small shared estimator; the IMU API call and
 * time reading are outside the critical section. */
void imu_sampler_task(intptr_t exinf)
{
    (void)exinf;
    for (;;) {
        if (wai_sem(SEM_IMU_TICK) != E_OK) break;
        if (!imu_available) continue;
        float gyro[3] = {0.0f, 0.0f, 0.0f};
        hub_imu_get_angular_velocity(gyro);
        const uint32_t now_hrt = (uint32_t)fch_hrt();
        if (loc_cpu() != E_OK) continue;
        const uint32_t elapsed_us = imu_estimator.last_sample_hrt
            ? (uint32_t)(now_hrt - imu_estimator.last_sample_hrt)
            : IMU_PERIOD_US;
        imu_estimator.last_sample_hrt = now_hrt;
        for (int k = 0; k < 3; ++k) {
            imu_estimator.gyro[k] = gyro[k];
        }
        imu_estimator.samples++;
        imu_estimator.dt_us = (uint16_t)(
            elapsed_us > 65535U ? 65535U : elapsed_us);
        if (imu_estimator.dt_us > imu_estimator.max_dt_us) {
            imu_estimator.max_dt_us = imu_estimator.dt_us;
        }
        if (imu_estimator.running) {
            /* Do not integrate an arbitrarily long scheduler stall. */
            if (elapsed_us > 0U && elapsed_us <= 50000U) {
                imu_estimator.yaw_deg +=
                    (gyro[2] - (imu_estimator.bias_valid
                        ? imu_estimator.z_bias_dps : 0.0f)) *
                    ((float)elapsed_us / 1000000.0f);
            }
        } else if (imu_estimator.stationary &&
                   fabsf(gyro[0]) <= 5.0f &&
                   fabsf(gyro[1]) <= 5.0f &&
                   fabsf(gyro[2]) <= 5.0f) {
            if (!imu_estimator.bias_valid &&
                imu_estimator.bias_samples < IMU_BIAS_SAMPLES) {
                imu_estimator.bias_sum += gyro[2];
                imu_estimator.bias_samples++;
                if (imu_estimator.bias_samples == IMU_BIAS_SAMPLES) {
                    imu_estimator.z_bias_dps =
                        imu_estimator.bias_sum / (float)IMU_BIAS_SAMPLES;
                    imu_estimator.bias_valid = true;
                }
            }
        } else if (!imu_estimator.bias_valid) {
            imu_estimator.bias_samples = 0U;
            imu_estimator.bias_sum = 0.0f;
        }
        unl_cpu();
    }
}

static bool wait_control_tick(void)
{
    return wai_sem(SEM_CONTROL_TICK) == E_OK;
}

static bool center_button_pressed(void)
{
    uint32_t pressed = 0;

    if (!read_hub_buttons(&pressed)) {
        return false;
    }

    return (pressed & (uint32_t)HUB_BUTTON_CENTER) != 0U;
}

static bool valid_reflection(int32_t value)
{
    return value >= 0 && value <= 100;
}

/* One RGB_I read feeds both legacy line reflectance and color recognition.
 * No second sensor-mode read or mode switching is performed. */
static bool read_color_sample(pup_device_t *sensor, color_sample_t *sample)
{
    sample->rgb = pup_color_sensor_rgb(sensor);
    if (sample->rgb.r > 1024U ||
        sample->rgb.g > 1024U ||
        sample->rgb.b > 1024U) {
        return false;
    }
    const uint32_t sum = (uint32_t)sample->rgb.r +
        (uint32_t)sample->rgb.g + (uint32_t)sample->rgb.b;
    sample->reflection = (int32_t)(sum * 100U / 3072U);
    return valid_reflection(sample->reflection);
}

/* Software-only RGB -> HSV. Hue is degrees [0,360), S/V are percentages. */
static color_features_t rgb_to_color_features(const pup_color_rgb_t *rgb, float normalized_reflection)
{
    const float r = (float)rgb->r / 1024.0f;
    const float g = (float)rgb->g / 1024.0f;
    const float b = (float)rgb->b / 1024.0f;
    const float maximum = fmaxf(r, fmaxf(g, b));
    const float minimum = fminf(r, fminf(g, b));
    const float delta = maximum - minimum;
    color_features_t out = {0};

    out.v_pct = maximum * 100.0f;
    out.s_pct = maximum > 0.0001f ? delta * 100.0f / maximum : 0.0f;
    if (delta > 0.0001f) {
        if (maximum == r) {
            out.h_deg = 60.0f * ((g - b) / delta);
            if (out.h_deg < 0.0f) out.h_deg += 360.0f;
        } else if (maximum == g) {
            out.h_deg = 60.0f * (((b - r) / delta) + 2.0f);
        } else {
            out.h_deg = 60.0f * (((r - g) / delta) + 4.0f);
        }
    }

    /* Use the per-sensor white/black calibration for achromatic classes.
     * Absolute RGB brightness varies with the sensor and room lighting.
     * Saturated samples are classified by hue instead of being called black
     * merely because a colored surface is dark. */
    if (out.v_pct <= 3.0f) out.s_pct = 0.0f;
    if (out.s_pct < 20.0f) {
        if (normalized_reflection <= LINE_DARK_THRESHOLD)
            out.color = COLOR_CLASS_BLACK;
        else if (normalized_reflection >= LINE_WHITE_THRESHOLD)
            out.color = COLOR_CLASS_WHITE;
        else
            out.color = COLOR_CLASS_OTHER;
    } else if (out.h_deg < 15.0f || out.h_deg >= 345.0f) {
        out.color = COLOR_CLASS_RED;
    } else if (out.h_deg >= 35.0f && out.h_deg < 70.0f) {
        out.color = COLOR_CLASS_YELLOW;
    } else if (out.h_deg >= 80.0f && out.h_deg < 165.0f) {
        out.color = COLOR_CLASS_GREEN;
    } else if (out.h_deg >= 190.0f && out.h_deg < 265.0f) {
        out.color = COLOR_CLASS_BLUE;
    } else {
        out.color = COLOR_CLASS_OTHER;
    }
    return out;
}

/* 白色面の基準値を使って、各センサーのライン横断検出器を初期化する */
static void init_sensor_crossing(
    sensor_crossing_t *sensor,
    float white_before)
{
    sensor->phase = CAL_SEEK_BLACK;
    sensor->white_before = white_before;
    sensor->threshold = white_before * CAL_BLACK_RATIO;
    sensor->black_sum = 0.0f;
    sensor->black_samples = 0;
    sensor->white_after_sum = 0.0f;
    sensor->white_after_samples = 0;
}

/* 各センサーについて、白 -> 黒 -> 白の変化を個別に追跡する */
static void update_sensor_crossing(
    sensor_crossing_t *sensor,
    int32_t reflection)
{
    const float value = (float)reflection;

    switch (sensor->phase) {
    case CAL_SEEK_BLACK:
        if (value <= sensor->threshold) {
            sensor->black_sum = value;
            sensor->black_samples = 1;
            sensor->phase = CAL_MEASURE_BLACK;
        }
        break;

    case CAL_MEASURE_BLACK:
        if (value <= sensor->threshold) {
            sensor->black_sum += value;
            sensor->black_samples++;
        } else {
            sensor->white_after_sum = value;
            sensor->white_after_samples = 1;
            sensor->phase = CAL_SEEK_WHITE_AFTER;

            if (sensor->white_after_samples >= CAL_WHITE_AFTER_SAMPLES) {
                sensor->phase = CAL_DONE;
            }
        }
        break;

    case CAL_SEEK_WHITE_AFTER:
        if (value > sensor->threshold) {
            sensor->white_after_sum += value;
            sensor->white_after_samples++;

            if (sensor->white_after_samples >= CAL_WHITE_AFTER_SAMPLES) {
                sensor->phase = CAL_DONE;
            }
        } else {
            /* 短い白色区間はノイズ、またはライン横断が完了していない状態とみなす */
            sensor->black_sum += value;
            sensor->black_samples++;
            sensor->white_after_sum = 0.0f;
            sensor->white_after_samples = 0;
            sensor->phase = CAL_MEASURE_BLACK;
        }
        break;

    case CAL_DONE:
    default:
        break;
    }
}

/* 横断する黒いラインを通過する間、低速で直進する。
 * 開始時は左右両方のセンサーが白い面を検出していなければならない。
 * 左右両方が白 -> 黒 -> 白を完了し、コントラスト検査に合格した場合だけ、
 * 校正結果を保存する。 */
static calibration_result_t calibrate_across_line(
    pup_motor_t *motor_left,
    pup_motor_t *motor_right,
    pup_device_t *sensor_left,
    pup_device_t *sensor_right,
    pup_device_t *start_stop_sensor,
    line_calibration_t *candidate)
{
    force_press_state_t force_press = {0};
    float white_left_sum = 0.0f;
    float white_right_sum = 0.0f;

    sensor_crossing_t left_crossing = {0};
    sensor_crossing_t right_crossing = {0};

    hub_display_char('W');
    syslog(LOG_NOTICE,
           "PID V2 CAL: keep both sensors on white; sampling baseline");

    /* 機体が動き始める前に、安定した白色基準値を取得する */
    for (unsigned int i = 0; i < CAL_WHITE_SAMPLES; i++) {
        if (!wait_control_tick()) {
            syslog(LOG_ERROR, "PID V2 CAL: control tick wait failed");
            return CAL_RESULT_FAILED;
        }

        if (center_button_pressed()) {
            syslog(LOG_NOTICE, "PID V2 CAL: cancelled before movement");
            return CAL_RESULT_CANCELLED;
        }

        if (update_force_press(
                &force_press,
                pup_force_sensor_touched(start_stop_sensor),
                (uint32_t)fch_hrt()) == FORCE_PRESS_LONG) {
            syslog(LOG_NOTICE,
                   "PID V2 CAL: program exit by force-sensor long press");
            return CAL_RESULT_EXIT;
        }

        color_sample_t sample_left = {0};
        color_sample_t sample_right = {0};
        const bool valid_left = read_color_sample(sensor_left, &sample_left);
        const bool valid_right = read_color_sample(sensor_right, &sample_right);
        const int32_t left = sample_left.reflection;
        const int32_t right = sample_right.reflection;

        if (!valid_left || !valid_right ||
            left < CAL_WHITE_MIN_REFLECT ||
            right < CAL_WHITE_MIN_REFLECT) {
            syslog(LOG_WARNING,
                   "PID V2 CAL: both sensors must start on white");
            return CAL_RESULT_FAILED;
        }

        white_left_sum += (float)left;
        white_right_sum += (float)right;
    }

    const float white_left_before =
        white_left_sum / (float)CAL_WHITE_SAMPLES;
    const float white_right_before =
        white_right_sum / (float)CAL_WHITE_SAMPLES;

    init_sensor_crossing(&left_crossing, white_left_before);
    init_sensor_crossing(&right_crossing, white_right_before);

    const int32_t start_left_count = pup_motor_get_count(motor_left);
    const int32_t start_right_count = pup_motor_get_count(motor_right);
    const uint32_t start_time = (uint32_t)fch_hrt();

    hub_display_char('C');
    syslog(LOG_NOTICE,
           "PID V2 CAL: crossing line at %d deg/s", CAL_SPEED);

    if (pup_motor_set_speed(motor_left, CAL_SPEED) != PBIO_SUCCESS ||
        pup_motor_set_speed(motor_right, CAL_SPEED) != PBIO_SUCCESS) {
        pup_motor_brake(motor_left);
        pup_motor_brake(motor_right);
        syslog(LOG_ERROR, "PID V2 CAL: failed to start motors");
        return CAL_RESULT_FAILED;
    }

    while (1) {
        if (!wait_control_tick()) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_ERROR, "PID V2 CAL: control tick wait failed");
            return CAL_RESULT_FAILED;
        }

        if (center_button_pressed()) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_NOTICE, "PID V2 CAL: cancelled by center button");
            return CAL_RESULT_CANCELLED;
        }

        if (update_force_press(
                &force_press,
                pup_force_sensor_touched(start_stop_sensor),
                (uint32_t)fch_hrt()) == FORCE_PRESS_LONG) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_NOTICE,
                   "PID V2 CAL: program exit by force-sensor long press");
            return CAL_RESULT_EXIT;
        }

        color_sample_t sample_left = {0};
        color_sample_t sample_right = {0};
        const bool valid_left = read_color_sample(sensor_left, &sample_left);
        const bool valid_right = read_color_sample(sensor_right, &sample_right);
        const int32_t reflection_left = sample_left.reflection;
        const int32_t reflection_right = sample_right.reflection;

        if (!valid_left || !valid_right) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_ERROR, "PID V2 CAL: invalid reflection reading");
            return CAL_RESULT_FAILED;
        }

        update_sensor_crossing(&left_crossing, reflection_left);
        update_sensor_crossing(&right_crossing, reflection_right);

        /* 左右両方のセンサーが、それぞれ白色面に戻るまで走行を続ける */
        if (left_crossing.phase == CAL_DONE &&
            right_crossing.phase == CAL_DONE) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            break;
        }

        const uint32_t elapsed_us =
            (uint32_t)((uint32_t)fch_hrt() - start_time);

        const int32_t delta_left =
            pup_motor_get_count(motor_left) - start_left_count;
        const int32_t delta_right =
            pup_motor_get_count(motor_right) - start_right_count;

        const int32_t travel_left = abs_int32(delta_left);
        const int32_t travel_right = abs_int32(delta_right);
        const int32_t max_travel =
            travel_left > travel_right ? travel_left : travel_right;

        if (elapsed_us > CAL_TIMEOUT_US ||
            max_travel > CAL_MAX_TRAVEL_DEG) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_WARNING,
                   "PID V2 CAL: line not completed within travel/time limit");
            return CAL_RESULT_FAILED;
        }

        if (elapsed_us > CAL_STALL_IGNORE_US &&
            (pup_motor_is_stalled(motor_left) ||
             pup_motor_is_stalled(motor_right))) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_ERROR, "PID V2 CAL: motor stalled");
            return CAL_RESULT_FAILED;
        }

        /* エンコーダの左右同期によって、校正時の走行経路を直進に保つ */
        int32_t correction =
            (travel_left - travel_right) * CAL_SYNC_GAIN;
        correction = clamp_int32(
            correction, -CAL_SYNC_LIMIT, CAL_SYNC_LIMIT);

        const int32_t speed_left =
            clamp_int32(CAL_SPEED - correction,
                        CAL_MIN_SPEED, CAL_MAX_SPEED);
        const int32_t speed_right =
            clamp_int32(CAL_SPEED + correction,
                        CAL_MIN_SPEED, CAL_MAX_SPEED);

        if (pup_motor_set_speed(motor_left, speed_left) != PBIO_SUCCESS ||
            pup_motor_set_speed(motor_right, speed_right) != PBIO_SUCCESS) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            syslog(LOG_ERROR, "PID V2 CAL: motor command failed");
            return CAL_RESULT_FAILED;
        }
    }

    if (left_crossing.black_samples < CAL_MIN_BLACK_SAMPLES ||
        right_crossing.black_samples < CAL_MIN_BLACK_SAMPLES ||
        left_crossing.white_after_samples < CAL_WHITE_AFTER_SAMPLES ||
        right_crossing.white_after_samples < CAL_WHITE_AFTER_SAMPLES) {
        syslog(LOG_WARNING, "PID V2 CAL: insufficient line samples");
        return CAL_RESULT_FAILED;
    }

    const float white_left_after =
        left_crossing.white_after_sum /
        (float)left_crossing.white_after_samples;
    const float white_right_after =
        right_crossing.white_after_sum /
        (float)right_crossing.white_after_samples;

    const float white_left =
        (white_left_before + white_left_after) * 0.5f;
    const float white_right =
        (white_right_before + white_right_after) * 0.5f;

    const float black_left =
        left_crossing.black_sum / (float)left_crossing.black_samples;
    const float black_right =
        right_crossing.black_sum / (float)right_crossing.black_samples;

    if ((white_left - black_left) < CAL_MIN_CONTRAST ||
        (white_right - black_right) < CAL_MIN_CONTRAST) {
        syslog(LOG_WARNING,
               "PID V2 CAL: insufficient white/black contrast L=%ld R=%ld",
               (long)((white_left - black_left) * 10.0f),
               (long)((white_right - black_right) * 10.0f));
        return CAL_RESULT_FAILED;
    }

    candidate->white_left = white_left;
    candidate->black_left = black_left;
    candidate->white_right = white_right;
    candidate->black_right = black_right;
    candidate->valid = true;

    syslog(LOG_NOTICE,
           "PID V2 CAL: L W/B=%ld/%ld R W/B=%ld/%ld",
           (long)(white_left * 10.0f),
           (long)(black_left * 10.0f),
           (long)(white_right * 10.0f),
           (long)(black_right * 10.0f));

    return CAL_RESULT_OK;
}

/* C-mode stage 2: the line crossing has already finished and both
 * motors have been braked. Re-estimate gyro Z while entirely stationary.
 * Leave the old correction intact if this stage is cancelled or fails. */
static calibration_result_t calibrate_stationary_gyro(
    pup_motor_t *motor_left,
    pup_motor_t *motor_right,
    pup_device_t *start_stop_sensor)
{
    if (!imu_available) {
        syslog(LOG_ERROR, "PID V2 CAL: IMU unavailable; gyro calibration failed");
        return CAL_RESULT_FAILED;
    }

    const uint32_t settle_start = (uint32_t)fch_hrt();
    const uint32_t settle_timeout_us = 2000000U;
    const uint32_t sample_timeout_us = 5000000U;
    const uint32_t settle_required_us = 300000U;
    uint32_t still_since = 0U;
    force_press_state_t force_press = {0};

    pup_motor_brake(motor_left);
    pup_motor_brake(motor_right);
    hub_display_char('G');
    syslog(LOG_NOTICE, "PID V2 CAL: line done; braking, wait for stationary gyro calibration");

    /* Ignore immediate post-brake motion. Require 300 ms continuous rest. */
    for (;;) {
        if (!wait_control_tick()) return CAL_RESULT_FAILED;
        const uint32_t now = (uint32_t)fch_hrt();
        if (center_button_pressed()) return CAL_RESULT_CANCELLED;
        if (update_force_press(&force_press,
                pup_force_sensor_touched(start_stop_sensor), now) == FORCE_PRESS_LONG) {
            return CAL_RESULT_EXIT;
        }

        const int32_t vl = pup_motor_get_speed(motor_left);
        const int32_t vr = pup_motor_get_speed(motor_right);
        float gyro[3] = {0.0f, 0.0f, 0.0f};
        hub_imu_get_angular_velocity(gyro);
        const bool still =
            abs_int32(vl) <= IMU_STATIONARY_DPS &&
            abs_int32(vr) <= IMU_STATIONARY_DPS &&
            fabsf(gyro[0]) <= 5.0f &&
            fabsf(gyro[1]) <= 5.0f &&
            fabsf(gyro[2]) <= 5.0f;
        if (still) {
            if (!still_since) still_since = now;
            if ((uint32_t)(now - still_since) >= settle_required_us) break;
        } else {
            still_since = 0U;
        }
        if ((uint32_t)(now - settle_start) >= settle_timeout_us) {
            syslog(LOG_WARNING, "PID V2 CAL: gyro did not settle");
            return CAL_RESULT_FAILED;
        }
    }

    /* The IMU task exclusively collects 400 stable samples at 400 Hz. */
    float old_bias = 0.0f;
    bool old_valid = false;
    if (loc_cpu() != E_OK) return CAL_RESULT_FAILED;
    old_bias = imu_estimator.z_bias_dps;
    old_valid = imu_estimator.bias_valid;
    imu_estimator.bias_samples = 0U;
    imu_estimator.bias_sum = 0.0f;
    imu_estimator.bias_valid = false;
    imu_estimator.stationary = true;
    imu_estimator.running = false;
    unl_cpu();

    const uint32_t sample_start = (uint32_t)fch_hrt();
    calibration_result_t outcome = CAL_RESULT_FAILED;
    for (;;) {
        if (!wait_control_tick()) break;
        const uint32_t now = (uint32_t)fch_hrt();
        if (center_button_pressed()) {
            outcome = CAL_RESULT_CANCELLED;
            break;
        }
        if (update_force_press(&force_press,
                pup_force_sensor_touched(start_stop_sensor), now) == FORCE_PRESS_LONG) {
            outcome = CAL_RESULT_EXIT;
            break;
        }
        const bool motor_still =
            abs_int32(pup_motor_get_speed(motor_left)) <= IMU_STATIONARY_DPS &&
            abs_int32(pup_motor_get_speed(motor_right)) <= IMU_STATIONARY_DPS;
        bool ready = false;
        uint32_t count = 0U;
        if (loc_cpu() != E_OK) break;
        imu_estimator.stationary = motor_still;
        ready = imu_estimator.bias_valid;
        count = imu_estimator.bias_samples;
        unl_cpu();
        if (ready && count == IMU_BIAS_SAMPLES) {
            outcome = CAL_RESULT_OK;
            break;
        }
        if ((uint32_t)(now - sample_start) >= sample_timeout_us) {
            syslog(LOG_WARNING,
                   "PID V2 CAL: gyro sample timeout samples=%lu",
                   (unsigned long)count);
            break;
        }
    }

    float bias = 0.0f;
    if (loc_cpu() != E_OK) return CAL_RESULT_FAILED;
    imu_estimator.stationary = false;
    if (outcome != CAL_RESULT_OK) {
        imu_estimator.z_bias_dps = old_bias;
        imu_estimator.bias_valid = old_valid;
        imu_estimator.bias_samples = old_valid ? IMU_BIAS_SAMPLES : 0U;
        imu_estimator.bias_sum = old_valid ? old_bias * (float)IMU_BIAS_SAMPLES : 0.0f;
    }
    bias = imu_estimator.z_bias_dps;
    unl_cpu();

    if (outcome == CAL_RESULT_OK) {
        syslog(LOG_NOTICE,
               "PID V2 CAL: gyro Z bias x100=%ld samples=%u",
               (long)(bias * 100.0f), (unsigned int)IMU_BIAS_SAMPLES);
    }
    return outcome;
}

/* 各センサーの生の反射光を共通の0～100の尺度に変換する。
 * 0 = 校正した黒、100 = 校正した白。 */
static float normalize_reflection(
    int32_t reflection,
    float black_value,
    float white_value)
{
    const float span = white_value - black_value;

    if (span < CAL_MIN_CONTRAST) {
        return 100.0f;
    }

    return clamp_float(
        ((float)reflection - black_value) * 100.0f / span,
        0.0f,
        100.0f
    );
}

/* MAIN_TASK：起動時のモード選択、移動校正、周期ライントレースを実行する */
void Main(intptr_t exinf)
{
    pup_motor_t *motor_left =
        pup_motor_get_device(LEFT_MOTOR);
    pup_motor_t *motor_right =
        pup_motor_get_device(RIGHT_MOTOR);

    if (motor_left == NULL || motor_right == NULL) {
        syslog(LOG_ERROR, "PID V2: motor not found on E/A (left=E, right=A)");
        if (motor_left != NULL) {
            pup_motor_stop(motor_left);
        }
        if (motor_right != NULL) {
            pup_motor_stop(motor_right);
        }
        ext_tsk();
    }

    if (pup_motor_setup(
            motor_left, PUP_DIRECTION_COUNTERCLOCKWISE, true)
            != PBIO_SUCCESS ||
        pup_motor_setup(
            motor_right, PUP_DIRECTION_CLOCKWISE, true)
            != PBIO_SUCCESS) {
        syslog(LOG_ERROR, "PID V2: motor setup failed");
        pup_motor_stop(motor_left);
        pup_motor_stop(motor_right);
        ext_tsk();
    }

    pup_motor_brake(motor_left);
    pup_motor_brake(motor_right);

    pup_device_t *sensor_left =
        pup_color_sensor_get_device(LEFT_COLOR_SENSOR);
    pup_device_t *sensor_right =
        pup_color_sensor_get_device(RIGHT_COLOR_SENSOR);
    pup_device_t *start_stop_sensor =
        pup_force_sensor_get_device(START_STOP_SENSOR);

    if (sensor_left == NULL || sensor_right == NULL) {
        syslog(LOG_ERROR, "PID V2: color sensor not found on B/D");
        pup_motor_stop(motor_left);
        pup_motor_stop(motor_right);
        ext_tsk();
    }

    if (start_stop_sensor == NULL) {
        syslog(LOG_ERROR, "PID V2: force sensor not found on C");
        pup_motor_stop(motor_left);
        pup_motor_stop(motor_right);
        ext_tsk();
    }

    imu_available = hub_imu_init() == PBIO_SUCCESS;
    syslog(imu_available ? LOG_NOTICE : LOG_WARNING,
           "PID V2: hub IMU %s", imu_available ? "available" : "unavailable");

    syslog(LOG_NOTICE,
           "PID V2: initialized; A/E motors, B/D colors, C force sensor");
    syslog(LOG_NOTICE,
           "PID V2: default calibration B=82.4/26.4 D=72.1/21.1");
    dly_tsk(3000000);

    syslog(LOG_NOTICE, "PID V2: encoder odometry + B/D line feedback");

    /* Completion tones are reserved for a fully successful C calibration. */
    hub_speaker_set_volume(5);

    /* 起動時は実測成功値をデフォルト校正値として使用する。
     * Cモードで校正に成功すれば、その実測値で上書きする。
     * 値はRAM上に保持され、電源再投入時はデフォルト値に戻る。 */
    app_mode_t next_menu_selection = MODE_L_COURSE;

    while (1) {
        const app_mode_t selected =
            select_mode(start_stop_sensor, next_menu_selection);

        if (selected == MODE_EXIT) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            hub_display_char('E');
            syslog(LOG_NOTICE, "PID V2: program terminated from mode menu");
            ext_tsk();
        }

        if (selected == MODE_CALIBRATION) {
            wait_hub_buttons_released();

            if (!start_control_clock()) {
                next_menu_selection = MODE_CALIBRATION;
                hub_display_char('E');
                syslog(LOG_ERROR, "PID V2 CAL: failed to start control clock");
                dly_tsk(1000000);
                continue;
            }

            line_calibration_t candidate = {0};
            calibration_result_t result =
                calibrate_across_line(
                    motor_left,
                    motor_right,
                    sensor_left,
                    sensor_right,
                    start_stop_sensor,
                    &candidate
                );

            /* Stage two is only executed if the white/black line crossing
             * succeeded. Do not commit either calibration on IMU failure. */
            if (result == CAL_RESULT_OK) {
                result = calibrate_stationary_gyro(
                    motor_left, motor_right, start_stop_sensor);
            }

            stop_control_clock();
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);

            if (result == CAL_RESULT_EXIT) {
                pup_motor_brake(motor_left);
                pup_motor_brake(motor_right);
                hub_display_char('E');
                syslog(LOG_NOTICE,
                       "PID V2: program terminated from calibration");
                ext_tsk();
            } else if (result == CAL_RESULT_OK) {
                next_menu_selection = MODE_L_COURSE;
                saved_calibration = candidate;
                saved_calibration.valid = true;

                hub_display_char('O');
                syslog(LOG_NOTICE,
                       "PID V2 CAL: line + gyro calibration complete; return to mode menu");
                /* Sound only after both calibration stages have succeeded. */
                hub_speaker_play_tone(880, 180);
                dly_tsk(240000U);
                hub_speaker_play_tone(1175, 250);
            } else if (result == CAL_RESULT_CANCELLED) {
                next_menu_selection = MODE_CALIBRATION;
                hub_display_char('X');
                syslog(LOG_NOTICE,
                       "PID V2 CAL: cancelled; previous calibration retained");
            } else {
                next_menu_selection = MODE_CALIBRATION;
                hub_display_char('E');
                syslog(LOG_WARNING,
                       "PID V2 CAL: failed; previous calibration retained; retry available");
                /* Failure: two descending tones, distinct from success.
                 * Cancel and program-exit intentionally stay silent. */
                hub_speaker_play_tone(520, 230);
                dly_tsk(290000U);
                hub_speaker_play_tone(330, 350);
            }

            dly_tsk(1000000);
            wait_hub_buttons_released();
            continue;
        }

        if (selected == MODE_EXPORT_DATA) {
            wait_hub_buttons_released();
            hub_display_char('D');
            /* A = whole run; 1..18 = 100-row ranges; R = resume from
             * first possibly incomplete row (up to 100 records). */
            unsigned pages=(run_log_count+EXPORT_PAGE_ROWS-1U)/EXPORT_PAGE_ROWS;
            unsigned page=export_resume_valid?pages+1U:0U;
            unsigned choices=pages+(export_resume_valid?1U:0U);
            bool select_ok=false;
            for(;;){
                if(page==0)hub_display_char('A');
                else if(page>pages)hub_display_char('R');
                else hub_display_number((int8_t)page);
                uint32_t bits=0;
                if(read_hub_buttons(&bits) && bits){
                    if(bits&HUB_BUTTON_CENTER){select_ok=true;break;}
                    if(bits&HUB_BUTTON_LEFT)page=page? page-1U:choices;
                    else if(bits&HUB_BUTTON_RIGHT)page=page==choices?0U:page+1U;
                    wait_hub_buttons_released();
                }
                if(pup_force_sensor_touched(start_stop_sensor))break;
                dly_tsk(20000U);
            }
            wait_hub_buttons_released();
            if(!select_ok)continue;
            export_selected_page=page>pages?UINT32_MAX:page;
            hub_display_char('D');
            (void)export_latest_data(start_stop_sensor);
            hub_display_char(csv_write_ok?'O':'E');
            dly_tsk(500000);
            if(!csv_write_ok){hub_display_number((int8_t)usb_export_error);dly_tsk(1200000);}
            wait_hub_buttons_released();
            continue;
        }

        if (selected == MODE_BATTERY) {
            wait_hub_buttons_released();
            const bool exit_requested = show_battery_mode(start_stop_sensor);
            if (exit_requested) {
                pup_motor_brake(motor_left);
                pup_motor_brake(motor_right);
                hub_display_char('E');
                ext_tsk();
            }
            next_menu_selection = MODE_BATTERY;
            wait_hub_buttons_released();
            continue;
        }

        if (!saved_calibration.valid) {
            next_menu_selection = MODE_CALIBRATION;
            hub_display_char('C');
            syslog(LOG_WARNING,
                   "PID V2: calibration required before line tracing");
            dly_tsk(1000000);
            wait_hub_buttons_released();
            continue;
        }

        if (!start_control_clock()) {
            hub_display_char('E');
            syslog(LOG_ERROR, "PID V2: failed to start control clock");
            dly_tsk(1000000);
            wait_hub_buttons_released();
            continue;
        }

#if ROUTE_FIELD_MODE
        const bool route_enabled = true; /* L and R are competition courses. */
        const bool right_boundary = selected == MODE_R_COURSE;
#else
        const bool right_boundary = selected == MODE_R_COURSE;
        const bool route_enabled = ROUTE_SEQUENCE_EXPERIMENT && right_boundary;
#endif
        bool active_right_boundary = right_boundary;
        route_cross_tone_t cross_tone = {0};
#if ROUTE_FIELD_MODE
        field_goal_t field_goal = {0};
#endif
#if ROUTE_SEQUENCE_EXPERIMENT
        unsigned crossing_event = 0U;
        route_edge_sequence_t route_seq;
#if ROUTE_DISTANCE_SWITCH
        route_distance_switch_t route_distance_switch;
#endif
        route_corner_detector_t route_corner;
#if ROUTE_IMU_HEADING
        route_heading_t route_heading;
        yaw_observer_v8_t yaw_observer;
        feature_anchor_v8_t feature_anchor;float fa_weight=.5f;
        bool route_heading_was_gyro = false;
#endif
        edge_crossing_t route_cross = {0};
        uint32_t route_settle_start = 0;
        bool route_settling = false;
        bool route_partial = false;
        float cand_blue_entry_mm=0,cand_blue_entry_yaw=0;
        unsigned cand_corner_ticks=0; float quiet_corner_s=0;
        bool route_t2_branch_started = false;
        uint32_t route_t2_branch_start_us = 0;
        float route_t2_branch_start_mm = 0.0f;
#if ROUTE_T2_ADAPTIVE_HEADING
        route_branch_assist_t route_branch_assist = {0};
#if ROUTE_LATE_BRANCH_ASSIST
        route_late_branch_t late_branch = {0};
#endif
#endif
        float route_lap_start_mm = 0.0f;
        float route_lap_last_deg = 0.0f;
        float route_lap_yaw_deg = 0.0f;
        bool route_lap_tracking = false;
        bool route_lap_clear = false;
#if ROUTE_LAP_EXIT_QUALIFY
        route_lap_exit_t route_lap_exit = {0};
#endif
#if ROUTE_OVERLAP_ENTRY_ASSIST
        route_overlap_entry_t overlap_entry = {0};
#endif
#if ROUTE_FINAL_DARK_BLUE_ASSIST
        bool exit_ref_valid=false, exit_blue_started=false;
        unsigned exit_ref_ticks=0, exit_blue_ticks=0;
        uint32_t exit_blue_us=0;
        float exit_ref_yaw=0.0f, exit_blue_mm=0.0f;
        bool exit_blue_window=false;
#endif
        uint32_t route_partial_start = 0;
        float route_partial_sign = 0.0f;
        float first_corner_mm = 0.0f, final_corner_mm = 0.0f;
        float lr_straight_boost = 0.0f;
        unsigned field_entry_level=0,field_early_red_ticks=0;
        float field_entry_yaw=0,field_entry_enc=0;
        unsigned branch_edge_ticks=0;
        int branch_edge_side=0;
        float branch_clear_mm=0;
        uint32_t branch_clear_us=0;
        bool branch_clear_started=false,branch_edge_wait=false;

        uint32_t field_entry_us=0;
        bool lr_final_blue_seen = false;
        float lr_last_blue_mm = 0.0f;
        unsigned lr_boost_ready_ticks = 0U;
#endif
        bool exit_boundary_swapped = false;
        bool exit_boundary_swap_pending = false;
        hub_display_char(right_boundary ? 'R' : 'L');

    bool running = false;
    bool run_finished = false;
    bool pid_initialized = false;
    bool overrun_warning_sent = false;
    bool reflection_filter_initialized = false;
    float filtered_left = 0.0f;
    float filtered_right = 0.0f;
    /* Slow per-sensor endpoint adaptation compensates for changing room light
     * while preserving the calibrated black/white contrast. */
    float adaptive_black_left = 0.0f;
    float adaptive_white_left = 0.0f;
    float adaptive_black_right = 0.0f;
    float adaptive_white_right = 0.0f;
    unsigned int loss_confirm_ticks = 0U;
    unsigned int transition_uncertain_ticks = 0U;
    uint32_t run_start_hrt = 0;
    force_press_state_t force_press = {0};
    uint32_t reported_overruns = 0;

    unsigned dist_eligible=0,dist_valid=0,dist_near=0,dist_applied=0,dist_boost=0;
    unsigned temporal_tracking=0,temporal_valid=0,temporal_borrowed=0,temporal_restart=0,temporal_gyro=0,temporal_heading=0;
    route_temporal_t temporal_state={0};
    bool segment_launch_uncertain=false;
    float speed_yaw_residual=0;unsigned speed_uncertain_ticks=0;
    bool late_t6_uncertain=false;
    bool middle_odo_uncertain=false;float middle_rate_residual=0;unsigned postblue_ticks=0,midlocal_ticks=0;float postblue_add=0,midlocal_add=0;
    float smooth_diff=0; bool smooth_valid=false; float cruise_cmd=0,cruise_good=0,cruise_bad=0;int cruise_zone=0;bool cruise_active=false; unsigned arc_speed_ready=0;float arc_speed_ratio=0; unsigned local_fast_ticks=0; float local_fast_add=0; unsigned curve_fast_ticks=0; float curve_fast_ratio=0; float ff_anchor_mm=0; unsigned ff_anchor_event=0; float ff_trim=1.0f; unsigned ff_fit_ticks=0; float center_trim=1.0f; unsigned center_fit_ticks=0; unsigned straight_ticks=0; float straight_yaw=0,straight_add=0; int straight_prev_zone=0;
    unsigned dist_near_ticks=0;
    float dist_extra=0.0f;
    float integral = 0.0f;
    float last_error = 0.0f;
    float derivative_filtered = 0.0f;
    int gain_mode=0,gain_pending=0;float gain_time=0,gain_kp=KP,gain_ki=KI,gain_kd=KD;
    bool recovery = false;
    uint32_t recovery_start = 0;
    float recovery_distance = 0.0f;
    float recovery_direction = 0.0f;
    bool recovery_soft = false;
    bool recovery_on_curve = false;
    uint32_t recovery_hard_start = 0U;
    /* Physical location of the black line relative to sensor pair:
     * -1 left(B), +1 right(D), 0 unknown. */
    int line_side = 0;
    int pending_side = 0;
    unsigned int pending_side_ticks = 0U;
    uint32_t line_side_hrt = 0U;
    float line_side_distance_mm = 0.0f;
    float line_side_heading_rad = 0.0f;
    float line_side_evidence = 0.0f;
    float last_reliable_error = 0.0f;
    uint32_t recovery_resume_hrt = 0U;
    float recovery_back_start_mm = 0.0f;
    bool recovery_back_started = false;
    unsigned int boundary_ticks = 0;
    float previous_steering = 0.0f;
    float blue_branch_direction = 0.0f;
    float blue_branch_start_distance_mm = 0.0f;
    float blue_branch_assist_distance_mm = BLUE_BRANCH_ASSIST_MM;
    float blue_branch_active_steer_dps = BLUE_BRANCH_STEER_DPS;
    bool blue_branch_heading_hold = false;
    float blue_branch_target_heading_rad = 0.0f;
    bool blue_branch_right_exit_event_lockout = false;
    float blue_branch_last_trigger_distance_mm = -1000000.0f;
    unsigned int blue_branch_event_count = 0U;

    odometry_t odometry = {0};

    uint32_t last_tick_hrt = 0;
    bool have_last_tick = false;
    unsigned int diagnostic_log_ticks = 0;
    unsigned int run_log_ticks = 0;
     syslog(LOG_NOTICE, "PID V2: boundary=%s; force C starts/stops", right_boundary ? "RIGHT" : "LEFT");
#if ROUTE_FIELD_MODE
     if (route_enabled) syslog(LOG_NOTICE, "FIELD %s: competition course, nominal line 20 mm, red-goal immediate brake, C to stop", right_boundary ? "R" : "L");
#endif

    while (1) {
        if (!wait_control_tick()) {
            syslog(LOG_ERROR, "PID V2: control semaphore wait failed");
            latest_run_end_reason = RUN_END_CONTROL_ERROR;
            latest_run_error_code = RUN_ERROR_CONTROL_CLOCK;
            latest_run_end_hrt = (uint32_t)fch_hrt();
            latest_run_error_elapsed_ms = running ?
                (latest_run_end_hrt - run_start_hrt) / 1000U : 0U;
            break;
        }

        /* 前回周期でセンサー異常・モーター異常を検出していた場合は、
         * 新しい走行を開始する前に制御ループを終了する。 */
        if (run_finished) {
            break;
        }

        const uint32_t now_hrt = (uint32_t)fch_hrt();
        if (route_cross_tone_due(&cross_tone, now_hrt, ROUTE_CROSS_TONE_US))
            hub_speaker_stop();
        uint32_t elapsed_us = CONTROL_PERIOD_US;

        if (have_last_tick) {
            elapsed_us = (uint32_t)(now_hrt - last_tick_hrt);
        } else {
            have_last_tick = true;
        }
        last_tick_hrt = now_hrt;
        const uint32_t actual_dt_us = elapsed_us;

        if (elapsed_us < CONTROL_DT_MIN_US) {
            elapsed_us = CONTROL_PERIOD_US;
        }
        if (elapsed_us > CONTROL_DT_MAX_US) {
            elapsed_us = CONTROL_DT_MAX_US;
            derivative_filtered = 0.0f;
        }
        const float dt = (float)elapsed_us / 1000000.0f;

        if (!overrun_warning_sent &&
            control_tick_overruns != reported_overruns) {
            reported_overruns = control_tick_overruns;
            overrun_warning_sent = true;
            syslog(LOG_WARNING,
                   "PID V2: control tick overrun detected");
        }

        /* Cの短押しは解放時に走行開始・終了へ割り当てる。
         * 5秒以上の長押しは、どの状態からでもプログラム終了とする。 */
        const force_press_event_t force_event = update_force_press(
            &force_press,
            pup_force_sensor_touched(start_stop_sensor),
            now_hrt
        );

        if (force_event == FORCE_PRESS_LONG) {
            if (running) {
                latest_run_end_reason = RUN_END_PROGRAM_EXIT;
                latest_run_end_hrt = now_hrt;
            }

            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            stop_control_clock();
            if (cross_tone.active) { hub_speaker_stop(); cross_tone.active = false; }
            hub_display_char('E');
            syslog(LOG_NOTICE,
                   "PID V2: program terminated by 5-second force-sensor hold");
            ext_tsk();
        }

        if (force_event == FORCE_PRESS_SHORT) {
            if (running) {
                if (imu_available && loc_cpu() == E_OK) {
                    imu_estimator.running = false;
                    imu_estimator.stationary = false;
                    unl_cpu();
                }
                running = false;
                run_finished = true;
                latest_run_end_reason = RUN_END_FORCE_SENSOR;
                latest_run_error_code = RUN_ERROR_FORCE_SENSOR_SHORT_PRESS;
                latest_run_error_elapsed_ms =
                    (uint32_t)(now_hrt - run_start_hrt) / 1000U;
                latest_force_press_duration_ms =
                    force_press.last_duration_us / 1000U;
                latest_run_error_left = (int32_t)latest_force_press_duration_ms;
                latest_run_error_right = 0;
                latest_run_end_hrt = now_hrt;
                pup_motor_brake(motor_left);
                pup_motor_brake(motor_right);

                integral = 0.0f;
                last_error = 0.0f;
                derivative_filtered = 0.0f;
                recovery = false;
                boundary_ticks = 0;
                line_side = 0;
                pending_side = 0;
                pending_side_ticks = 0U;
                line_side_hrt = 0U;
                line_side_evidence = 0.0f;
                last_reliable_error = 0.0f;
                transition_uncertain_ticks = 0U;
                recovery_resume_hrt = 0U;
                recovery_soft = false;
                recovery_back_started = false;
                previous_steering = 0.0f;
                pid_initialized = false;

                syslog(LOG_NOTICE,
                       "PID V2: stopped by force sensor C; press_ms=%lu "
                       "ODO D=%ld X=%ld Y=%ld H=%ld",
                       (unsigned long)latest_force_press_duration_ms,
                       (long)odometry.distance_mm,
                       (long)odometry.x_mm,
                       (long)odometry.y_mm,
                       (long)(odometry.heading_rad * ODOM_RAD_TO_DEG));
            } else {
                running = true;
                run_finished = false;
                clear_latest_run_log();
                latest_run_valid = true;
                latest_right_boundary = right_boundary;
                latest_field_mode = ROUTE_FIELD_MODE && route_enabled;
                latest_run_start_hrt = now_hrt;
                latest_run_end_hrt = 0;
                latest_run_end_reason = RUN_END_RUNNING;
                latest_run_error_code = RUN_ERROR_NONE;
                latest_run_error_elapsed_ms = 0;
                latest_run_error_left = 0;
                latest_run_error_right = 0;
                latest_force_press_duration_ms = 0;
                run_start_hrt = now_hrt;
                quiet_corner_s=0; smooth_diff=0; smooth_valid=false;
                gain_mode=gain_pending=0;gain_time=0;gain_kp=KP;gain_ki=KI;gain_kd=KD;cruise_cmd=cruise_good=cruise_bad=0;cruise_zone=0;cruise_active=false;arc_speed_ready=0;arc_speed_ratio=0;local_fast_ticks=0;local_fast_add=0;curve_fast_ticks=0;curve_fast_ratio=0;ff_anchor_mm=0;ff_anchor_event=0;ff_trim=1.0f;ff_fit_ticks=0;center_trim=1.0f;center_fit_ticks=0;straight_ticks=0;straight_yaw=0;straight_add=0;straight_prev_zone=0;late_t6_uncertain=false;postblue_ticks=0;postblue_add=0;midlocal_ticks=0;midlocal_add=0;middle_odo_uncertain=false;middle_rate_residual=0;
                segment_launch_uncertain=false;dist_near_ticks=0;dist_extra=0.0f;speed_yaw_residual=0;speed_uncertain_ticks=0;
#if ROUTE_FIELD_MODE
                field_goal = (field_goal_t){0};
#endif
#if ROUTE_SEQUENCE_EXPERIMENT
                crossing_event = 0U;
                route_edge_sequence_init(&route_seq, ROUTE_T2_US, ROUTE_T6_US, ROUTE_T7_US);
#if ROUTE_DISTANCE_SWITCH
                route_seq.distance_switch_enabled = true;
                route_distance_switch_reset(&route_distance_switch);
#endif
                route_corner_init(&route_corner, 0.0f);
                first_corner_mm = final_corner_mm = 0.0f;
                lr_straight_boost = 0.0f;
                field_entry_level=field_early_red_ticks=0;
                field_entry_yaw=field_entry_enc=0;field_entry_us=0;
                branch_edge_ticks=0;branch_edge_side=0;
                branch_clear_mm=0;branch_clear_us=0;
                branch_clear_started=false;branch_edge_wait=false;

                lr_final_blue_seen = false;
                lr_last_blue_mm = 0.0f;
                lr_boost_ready_ticks = 0U;
#if ROUTE_IMU_HEADING
                route_heading_reset(&route_heading);
                y8_reset(&yaw_observer);fa8_reset(&feature_anchor);fa_weight=.5f;
                route_heading_was_gyro = false;
#endif
                route_cross = (edge_crossing_t){0};
                route_settling = false;
                route_partial = false;
#if ROUTE_FINAL_DARK_BLUE_ASSIST
                exit_ref_valid=exit_blue_started=exit_blue_window=false; exit_ref_ticks=exit_blue_ticks=0;
#endif
#if ROUTE_OVERLAP_ENTRY_ASSIST
                route_overlap_entry_reset(&overlap_entry);
#endif
                route_t2_branch_started = false;
#if ROUTE_T2_ADAPTIVE_HEADING
                route_branch_assist_reset(&route_branch_assist);
#if ROUTE_LATE_BRANCH_ASSIST
                route_late_branch_reset(&late_branch);
#endif
#endif
                route_lap_tracking = false;
                route_lap_clear = false;
#if ROUTE_LAP_EXIT_QUALIFY
                route_lap_exit_reset(&route_lap_exit);
#endif
                active_right_boundary = right_boundary;
#endif
                if (imu_available && loc_cpu() == E_OK) {
                    imu_estimator.yaw_deg = 0.0f;
                    imu_estimator.running = true;
                    imu_estimator.stationary = false;
                    imu_estimator.samples = 0U;
                    imu_estimator.max_dt_us = 0U;
                    imu_estimator.overruns = 0U;
                    unl_cpu();
                }
                diagnostic_log_ticks = 0;
                run_log_ticks = 0;

                integral = 0.0f;
                last_error = 0.0f;
                derivative_filtered = 0.0f;
                recovery = false;
                boundary_ticks = 0;
                recovery_resume_hrt = 0U;
                recovery_soft = false;
                previous_steering = 0.0f;
                pid_initialized = false;
                reflection_filter_initialized = false;
                loss_confirm_ticks = 0U;
                line_side = 0;
                pending_side = 0;
                pending_side_ticks = 0U;
                line_side_hrt = 0U;
                line_side_evidence = 0.0f;
                last_reliable_error = 0.0f;
                transition_uncertain_ticks = 0U;
                reset_odometry(&odometry);

                syslog(LOG_NOTICE,
                       "PID V2: started by force sensor C; press_ms=%lu",
                       (unsigned long)(force_press.last_duration_us / 1000U));
            }
        }

        if (run_finished) {
            break;
        }

        /* 車輪エンコーダのみで相対位置・方位・速度を更新する。 */
        update_odometry(&odometry, motor_left, motor_right, dt);

        /* Motion state is computed from the filtered curvature below. */

        if (!running) {
            if (imu_available) {
                const int32_t measured_left = pup_motor_get_speed(motor_left);
                const int32_t measured_right = pup_motor_get_speed(motor_right);
                const bool is_stationary =
                    abs_int32(measured_left) <= IMU_STATIONARY_DPS &&
                    abs_int32(measured_right) <= IMU_STATIONARY_DPS;
                if (loc_cpu() == E_OK) {
                    imu_estimator.stationary = is_stationary;
                    unl_cpu();
                }
            }
            /* モーター停止中もB/Dの認識状態を表示し、走行前にラインとの位置関係を確認する。 */
            color_sample_t idle_sample_left = {0};
            color_sample_t idle_sample_right = {0};
            const bool idle_valid_left = read_color_sample(sensor_left, &idle_sample_left);
            const bool idle_valid_right = read_color_sample(sensor_right, &idle_sample_right);
            const int32_t idle_left = idle_sample_left.reflection;
            const int32_t idle_right = idle_sample_right.reflection;
            if (!idle_valid_left || !idle_valid_right) {
                set_line_status_light(LINE_STATE_INVALID, right_boundary);
            } else {
                const float idle_norm_left = normalize_reflection(
                    idle_left,
                    saved_calibration.black_left,
                    saved_calibration.white_left);
                const float idle_norm_right = normalize_reflection(
                    idle_right,
                    saved_calibration.black_right,
                    saved_calibration.white_right);
                const line_state_t idle_state = classify_line_state(
                    idle_norm_left,
                    idle_norm_right);
                set_line_status_light(idle_state, right_boundary);
            }

            /* 待機中はモーターを動かさず、オドメトリだけを診断する。 */
            diagnostic_log_ticks++;
            if (diagnostic_log_ticks >= DIAGNOSTIC_LOG_INTERVAL_TICKS) {
                diagnostic_log_ticks = 0;
                syslog(LOG_NOTICE, "IDLE B=%ld D=%ld C=%d",
                       (long)idle_left, (long)idle_right,
                       force_press.active ? 1 : 0);
            }
            continue;
        }

        color_sample_t sample_left = {0};
        color_sample_t sample_right = {0};
        const bool valid_left = read_color_sample(sensor_left, &sample_left);
        const bool valid_right = read_color_sample(sensor_right, &sample_right);
        const int32_t reflection_left = sample_left.reflection;
        const int32_t reflection_right = sample_right.reflection;
        if (!valid_left || !valid_right) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            running = false;
            run_finished = true;
            latest_run_end_reason = RUN_END_COLOR_SENSOR_ERROR;
            latest_run_error_code = RUN_ERROR_COLOR_SENSOR_INVALID;
            latest_run_error_elapsed_ms =
                (uint32_t)(now_hrt - run_start_hrt) / 1000U;
            latest_run_error_left = reflection_left;
            latest_run_error_right = reflection_right;
            latest_run_end_hrt = now_hrt;
            set_line_status_light(LINE_STATE_INVALID, right_boundary);
            pid_initialized = false;
            integral = 0.0f;
            derivative_filtered = 0.0f;
            syslog(LOG_ERROR, "PID V2: invalid color sensor reading");
            continue;
        }

        /* Keep the raw readings in the CSV, but use a 30 ms low-pass filter
         * for steering and line-state transitions. This rejects isolated
         * reflections from room lighting without moving calibration targets. */
        if (!reflection_filter_initialized) {
            filtered_left = (float)reflection_left;
            filtered_right = (float)reflection_right;
            adaptive_black_left = saved_calibration.black_left;
            adaptive_white_left = saved_calibration.white_left;
            adaptive_black_right = saved_calibration.black_right;
            adaptive_white_right = saved_calibration.white_right;
            reflection_filter_initialized = true;
        } else {
            const float a = clamp_float(
                dt / (REFLECTION_FILTER_TAU_S + dt), 0.0f, 1.0f);
            filtered_left += a * ((float)reflection_left - filtered_left);
            filtered_right += a * ((float)reflection_right - filtered_right);
        }
        /* Learn endpoints only during a clear black/white edge observation.
         * This avoids adapting while both sensors see the stripe, a junction,
         * or an ambiguous transition. Each sensor updates its own endpoints. */
        const float preliminary_left = normalize_reflection(
            (int32_t)(filtered_left + 0.5f),
            adaptive_black_left, adaptive_white_left);
        const float preliminary_right = normalize_reflection(
            (int32_t)(filtered_right + 0.5f),
            adaptive_black_right, adaptive_white_right);
        const float ambient_alpha = clamp_float(dt / (0.75f + dt), 0.0f, 0.04f);
        if (preliminary_left >= 55.0f && preliminary_right <= 45.0f &&
            preliminary_left - preliminary_right >= 35.0f) {
            adaptive_white_left += ambient_alpha * (filtered_left - adaptive_white_left);
            adaptive_black_right += ambient_alpha * (filtered_right - adaptive_black_right);
        } else if (preliminary_right >= 55.0f && preliminary_left <= 45.0f &&
                   preliminary_right - preliminary_left >= 35.0f) {
            adaptive_white_right += ambient_alpha * (filtered_right - adaptive_white_right);
            adaptive_black_left += ambient_alpha * (filtered_left - adaptive_black_left);
        }
        /* Keep adaptive endpoints physically tied to the measured calibration.
         * A partially covered lens is not evidence that true black brightened.
         * The user reports modest room-light differences. */
        if(route_enabled){
            float ls=saved_calibration.white_left-saved_calibration.black_left;
            float rs=saved_calibration.white_right-saved_calibration.black_right;
            float cand_final_cap=0.6f;
            if(!right_boundary && ff_anchor_event==8U)
                cand_final_cap-=.45f*clamp_float((odometry.distance_mm-ff_anchor_mm-1180.0f)/200.0f,0.,1.);
            adaptive_black_left=clamp_float(adaptive_black_left,saved_calibration.black_left-.15f*ls,saved_calibration.black_left+cand_final_cap*ls);
            adaptive_black_right=clamp_float(adaptive_black_right,saved_calibration.black_right-.15f*rs,saved_calibration.black_right+cand_final_cap*rs);
            adaptive_white_left=clamp_float(adaptive_white_left,saved_calibration.white_left-.15f*ls,saved_calibration.white_left+.15f*ls);
            adaptive_white_right=clamp_float(adaptive_white_right,saved_calibration.white_right-.15f*rs,saved_calibration.white_right+.15f*rs);
        }
        /* Never allow the learned black/white span to collapse. */
        if (adaptive_white_left < adaptive_black_left + 12.0f)
            adaptive_white_left = adaptive_black_left + 12.0f;
        if (adaptive_white_right < adaptive_black_right + 12.0f)
            adaptive_white_right = adaptive_black_right + 12.0f;
        float normalized_left = normalize_reflection(
            (int32_t)(filtered_left + 0.5f),
            (int32_t)(adaptive_black_left + 0.5f),
            (int32_t)(adaptive_white_left + 0.5f));
        float normalized_right = normalize_reflection(
            (int32_t)(filtered_right + 0.5f),
            (int32_t)(adaptive_black_right + 0.5f),
            (int32_t)(adaptive_white_right + 0.5f));

        const color_features_t color_left = rgb_to_color_features(
            &sample_left.rgb, normalized_left);
        const color_features_t color_right = rgb_to_color_features(
            &sample_right.rgb, normalized_right);
        const bool blue_left = color_left.color == COLOR_CLASS_BLUE;
        const bool blue_right = color_right.color == COLOR_CLASS_BLUE;
#if ROUTE_FIELD_MODE
        if (route_enabled) {
            const field_goal_status_t old_goal = field_goal.status;
            const bool armed = route_seq.state == ROUTE_SEQ_DONE &&
                route_cross.status == EDGE_ACQUIRED && !route_settling;
            const bool red = color_left.color == COLOR_CLASS_RED || color_right.color == COLOR_CLASS_RED;

            if(!armed && red && ff_anchor_event>=1U && ff_anchor_event<=6U) {
                if(++field_early_red_ticks>=3U){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"FIELD_BRANCH unarmed red: route incomplete");break;
                }
            }else field_early_red_ticks=0;
            const field_goal_status_t goal = field_goal_update(&field_goal, armed, red,
                now_hrt, odometry.distance_mm, 3U, 0.0f, ROUTE_GOAL_LIMIT_US);
            if (goal != FIELD_GOAL_WAIT && old_goal == FIELD_GOAL_WAIT)
                syslog(LOG_NOTICE, "FIELD red detected; immediate brake and confirm");
            if (goal != FIELD_GOAL_WAIT) {
                latest_goal_advance_mmx10 = (int32_t)((odometry.distance_mm-field_goal.start_mm)*10.0f);
                latest_goal_advance_ms = (uint32_t)(now_hrt-field_goal.start_us)/1000U;
            }
            if (goal == FIELD_GOAL_REACHED || goal == FIELD_GOAL_TIMEOUT) {
                pup_motor_brake(motor_left);
                pup_motor_brake(motor_right);
                latest_run_end_reason = goal == FIELD_GOAL_REACHED ? RUN_END_RED_GOAL : RUN_END_GOAL_TIMEOUT;
                latest_run_end_hrt = now_hrt;
                syslog(LOG_NOTICE, "FIELD goal stop status=%s travel_mmx10=%ld elapsed_ms=%lu",
                    goal == FIELD_GOAL_REACHED ? "RED_GOAL" : "GOAL_TIMEOUT",
                    (long)((odometry.distance_mm - field_goal.start_mm)*10.0f),
                    (unsigned long)((now_hrt-field_goal.start_us)/1000U));
                break;
            }
            if (goal == FIELD_GOAL_ADVANCE) {
                /* First armed red sample starts braking; no additional commanded travel.
                 * Confirm consecutive red observations while braking. */
                const pbio_error_t l = pup_motor_brake(motor_left);
                const pbio_error_t r = pup_motor_brake(motor_right);
                if (l != PBIO_SUCCESS || r != PBIO_SUCCESS) {
                    pup_motor_brake(motor_left);
                    pup_motor_brake(motor_right);
                    latest_run_end_reason = RUN_END_MOTOR_ERROR;
                    latest_run_error_code = RUN_ERROR_MOTOR_COMMAND;
                    latest_run_error_elapsed_ms = (uint32_t)(now_hrt - run_start_hrt)/1000U;
                    latest_run_error_left = (int32_t)l;
                    latest_run_error_right = (int32_t)r;
                    latest_run_end_hrt = now_hrt;
                    syslog(LOG_ERROR, "FIELD goal motor command failed L=%d R=%d", (int)l, (int)r);
                    break;
                }
                continue;
            }
        }
#endif
#if ROUTE_SEQUENCE_EXPERIMENT
        float route_bias = 0.0f;
        float route_t2_branch_bias = 0.0f;
        if (route_enabled) {
            const bool visible = normalized_left < LINE_WHITE_THRESHOLD || normalized_right < LINE_WHITE_THRESHOLD || blue_left || blue_right;
            if (route_settling) {
                const bool matched_edge = active_right_boundary
                    ? normalized_left <= 45 && normalized_right >= 70
                    : normalized_right <= 45 && normalized_left >= 70;
                if (!matched_edge || recovery || !visible) route_settle_start = now_hrt;
                else if ((uint32_t)(now_hrt-route_settle_start) >= ROUTE_SETTLE_US) {
                    route_settling = false;
                    syslog(LOG_NOTICE,"ROUTE settled_ms=%lu",(unsigned long)((now_hrt-run_start_hrt)/1000U));
                }
            }
            float route_yaw = odometry.heading_rad * ODOM_RAD_TO_DEG;
            float route_yaw_rate = odometry.encoder_yaw_rate_deg_s;
#if ROUTE_IMU_HEADING
            float gyro_yaw = 0.0f, gyro_rate = 0.0f;
            uint32_t gyro_stamp = 0U;
            bool gyro_valid = false;
            if (imu_available && loc_cpu() == E_OK) {
                gyro_stamp = imu_estimator.last_sample_hrt;
                gyro_yaw = imu_estimator.yaw_deg;
                gyro_rate = imu_estimator.gyro[2]-imu_estimator.z_bias_dps;
                gyro_valid = imu_estimator.bias_valid && imu_estimator.samples > 0U &&
                    imu_estimator.dt_us <= 20000U;
                unl_cpu();
                gyro_valid = gyro_valid && (uint32_t)((uint32_t)fch_hrt()-gyro_stamp) <= 20000U;
            }
            /* Correct only from observed, known straight geometries. */
            y8_update(&yaw_observer,route_yaw,gyro_yaw,odometry.distance_mm,dt,gyro_valid,false,false);
            unsigned fa_zone=0;
            if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U &&
               odometry.distance_mm>=350 && odometry.distance_mm<=1300)fa_zone=1;
            else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U &&
               first_corner_mm>0 && odometry.distance_mm-first_corner_mm>=240 &&
               odometry.distance_mm-first_corner_mm<=710)fa_zone=2;
            else if(route_seq.state==ROUTE_SEQ_DONE && feature_anchor.final_seen &&
               odometry.distance_mm-feature_anchor.last_blue_mm>=135 &&
               odometry.distance_mm-feature_anchor.last_blue_mm<=700)fa_zone=3;
            bool fa_good=gyro_valid && visible && !recovery && recovery_resume_hrt==0 &&
               !route_settling && !route_partial && !route_corner.turning &&
               route_cross.status!=EDGE_CROSSING && !blue_left && !blue_right &&
               color_left.color!=COLOR_CLASS_RED && color_right.color!=COLOR_CLASS_RED &&
               fminf(normalized_left,normalized_right)<73 && fmaxf(normalized_left,normalized_right)>40 &&
               normalized_left+normalized_right<170 && fabsf(route_yaw_rate)<20 && fabsf(gyro_rate)<24;
            if(fa8_straight(&feature_anchor,&yaw_observer,fa_zone,fa_good,route_yaw,gyro_yaw,
                odometry.distance_mm,dt,right_boundary?1.f:-1.f)){
                syslog(LOG_NOTICE,"FEATURE_V8 straight=%u e_err=%ld g_err=%ld e_corr=%ld g_corr=%ld",
                    feature_anchor.completed,(long)(10*feature_anchor.e_error),(long)(10*feature_anchor.g_error),
                    (long)(1e6*yaw_observer.e_per_mm_target),(long)(1000*yaw_observer.g_target));
            }
            /* Wheel-primary only in identifiable straight sections. Keep
               prior fusion in corners/branch/lap, where slip is plausible. */
            float fa_desired=(fa_zone && fa_good)?.30f:.50f;
            fa_weight+=dt/(.40f+dt)*(fa_desired-fa_weight);
            const float y8_e_rate=route_yaw_rate-yaw_observer.e_per_mm*odometry.linear_speed_mm_s;
            const float y8_g_rate=gyro_rate-yaw_observer.g_bias;
            /* Persistent gyro/encoder disagreement is observable,
             * absolute true pose is not. Revert the extra acceleration
             * for this run when the two sources disagree substantially. */
            if(gyro_valid && (0 || right_boundary)){
                speed_yaw_residual+=dt/(0.25f+dt)*(gyro_rate-route_yaw_rate-speed_yaw_residual);
                if(fabsf(speed_yaw_residual)>1.6f ||
                   fabsf(remainderf(gyro_yaw-route_yaw,360.0f))>16.0f){
                    if(speed_uncertain_ticks<40U)++speed_uncertain_ticks;
                }else speed_uncertain_ticks=0U;
                if(speed_uncertain_ticks>=40U)segment_launch_uncertain=true;
            }else speed_uncertain_ticks=0U;
            if(!right_boundary && gyro_valid){
                middle_rate_residual+=dt/(0.25f+dt)*(gyro_rate-route_yaw_rate-middle_rate_residual);
                if(fabsf(middle_rate_residual)>1.00f ||
                   fabsf(remainderf(gyro_yaw-route_yaw,360.0f))>10.0f)
                    middle_odo_uncertain=true;
            }
            route_heading_update(&route_heading,route_yaw-yaw_observer.e_off,y8_e_rate,
                gyro_yaw-yaw_observer.g_off,y8_g_rate,gyro_stamp,gyro_valid,fa_weight);
            route_yaw = route_heading.yaw_deg;
            route_yaw_rate = route_heading.rate_dps;
            if (route_heading.gyro_used != route_heading_was_gyro) {
                syslog(LOG_NOTICE,"ROUTE heading source=%s",route_heading.gyro_used?"imu_fused":"encoder");
                route_heading_was_gyro = route_heading.gyro_used;
            }
#endif
            unsigned fa_mark=0;
            if(ff_anchor_event==2U && route_seq.t2_black_seen && route_cross.status==EDGE_ACQUIRED &&
               !route_settling && visible && !recovery &&
               (right_boundary ? field_entry_level>=2U :
                 (odometry.distance_mm-ff_anchor_mm>=220 &&
                  remainderf(-route_yaw-field_entry_yaw,360)>=20 &&
                  remainderf(-odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360)>=14))) fa_mark=1;
            if(ff_anchor_event==4U && !route_partial && visible && !blue_left && !blue_right && !recovery)fa_mark=2;
            if(ff_anchor_event==5U && route_cross.status==EDGE_ACQUIRED && !route_settling)fa_mark=3;
            if(fa_mark && fa8_blue(&feature_anchor,fa_mark,odometry.distance_mm))
                syslog(LOG_NOTICE,"FEATURE_V8 blue=%u mm=%ld",fa_mark,(long)feature_anchor.last_blue_mm);
            if(fa8_final_blue(&feature_anchor,route_seq.state==ROUTE_SEQ_DONE &&
                route_cross.status==EDGE_ACQUIRED && !route_settling && !recovery,
                blue_left||blue_right,visible && (color_left.color==COLOR_CLASS_BLACK||color_right.color==COLOR_CLASS_BLACK),
                odometry.distance_mm,dt))
                syslog(LOG_NOTICE,"FEATURE_V8 final blue mm=%ld",(long)feature_anchor.last_blue_mm);
            /* Canonical R-course coordinates for route-specific gates only. */
            const float course_sign = right_boundary ? 1.0f : -1.0f;
            const float course_left = right_boundary ? normalized_left : normalized_right;
            const float course_right = right_boundary ? normalized_right : normalized_left;
            route_yaw *= course_sign;
            route_yaw_rate *= course_sign;


            if(!right_boundary && ff_anchor_event==2U &&
               route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE){
                float rel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                if((rel>440 && dy<8 && de<8) ||
                   (rel>760 && dy<19 && de<19)){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"BRANCH_V6 L insufficient curvature; stop");break;
                }
            }
            if(right_boundary && ff_anchor_event==2U &&
              route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE){
                float travel=odometry.distance_mm-ff_anchor_mm;
                float dy=remainderf(route_yaw-field_entry_yaw,360.0f);
                float de=remainderf(odometry.heading_rad*ODOM_RAD_TO_DEG-field_entry_enc,360.0f);
                bool edge_ok=route_cross.status==EDGE_ACQUIRED && !route_settling &&
                    !recovery && visible && !blue_left && !blue_right &&
                    normalized_left<=45 && normalized_right>=70;
                if(field_entry_level==0 && travel>=90 && dy>=12 && de>=8 && edge_ok){
                    field_entry_level=1;
                    syslog(LOG_NOTICE,"FIELD_BRANCH curvature confirmed tier=1");
                }
                if(field_entry_level==1 && travel>=250 && dy>=27 && de>=20 && edge_ok){
                    field_entry_level=2;
                    syslog(LOG_NOTICE,"FIELD_BRANCH curvature confirmed tier=2");
                }
                if((field_entry_level==0 && travel>380) ||
                   (field_entry_level<2 && (travel>730 || (uint32_t)(now_hrt-field_entry_us)>11000000U))){
                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"FIELD_BRANCH insufficient curvature tier=%u mm=%ld yaw=%ld enc=%ld",
                      field_entry_level,(long)travel,(long)dy,(long)de);break;
                }
            }
            if (route_lap_tracking) {
                float dy = route_yaw - route_lap_last_deg;
                if (dy > 180.0f) dy -= 360.0f;
                if (dy < -180.0f) dy += 360.0f;
                if (!recovery || (recovery_on_curve && odometry.linear_speed_mm_s>5.0f)) route_lap_yaw_deg += dy;
                route_lap_last_deg = route_yaw;
                if ((ROUTE_LAP_ARM_ON_BLUE || (!blue_left && !blue_right)) &&
                    odometry.distance_mm - route_lap_start_mm >= 820.0f &&
                    fabsf(route_lap_yaw_deg) >= 215.0f) {
                    if (!route_lap_clear) syslog(LOG_NOTICE,"ROUTE lap armed mm=%ld yaw=%ld",
                        (long)(odometry.distance_mm-route_lap_start_mm),(long)route_lap_yaw_deg);
                    route_lap_clear = true;
                }
            }
#if ROUTE_DISTANCE_SWITCH
            if (route_seq.state == ROUTE_SEQ_WAIT_T6 || route_seq.state == ROUTE_SEQ_WAIT_T7) {
                float t6_dist=ROUTE_T6_DIST_MM;
#if ROUTE_IMU_HEADING
                if(!right_boundary && gyro_valid &&
                   fabsf(remainderf(gyro_yaw-odometry.heading_rad*ODOM_RAD_TO_DEG,360.0f))>30.0f)
                    {t6_dist=230.0f;if(route_seq.state==ROUTE_SEQ_WAIT_T6)late_t6_uncertain=true;}
#endif
                const float target_mm = route_seq.state == ROUTE_SEQ_WAIT_T6 ? t6_dist : ROUTE_T7_DIST_MM;
                const route_distance_status_t status = route_distance_switch_update(&route_distance_switch,
                    now_hrt, odometry.distance_mm, target_mm, ROUTE_DISTANCE_SWITCH_MAX_US);
                route_seq.distance_switch_ready = status == ROUTE_DISTANCE_READY;
                if (status == ROUTE_DISTANCE_FAILED) {
                    latest_run_end_reason = RUN_END_LINE_LOST;
                    latest_run_end_hrt = now_hrt;
                    syslog(LOG_WARNING, "ROUTE distance switch failed; state=%d", (int)route_seq.state);
                    break;
                }
            }
#endif

            /* An unresolved exit must not become a second lap. Local turn
               evidence is relative to event 4; bound both angle AND distance
               to tolerate an isolated encoder/gyro error without indefinite
               circling. A missing color cue fails safely. */
            bool lap_exit_window=route_lap_tracking && route_lap_clear &&
               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE || route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE);
            /* Treat a faint but physically blue RGB sample as additional evidence
               only on the armed return arm. Dark neutral RGB alone is not blue. */
            bool lap_bl=blue_left || (lap_exit_window && color_left.h_deg>=190 && color_left.h_deg<=265 &&
                color_left.s_pct>=10 && (int)sample_left.rgb.b-(int)sample_left.rgb.r>=20 &&
                normalized_left<85 && normalized_left>8);
            bool lap_br=blue_right || (lap_exit_window && color_right.h_deg>=190 && color_right.h_deg<=265 &&
                color_right.s_pct>=10 && (int)sample_right.rgb.b-(int)sample_right.rgb.r>=20 &&
                normalized_right<85 && normalized_right>8);
            if(route_lap_tracking && route_lap_clear &&
               (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
                route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE) &&
               fabsf(route_lap_yaw_deg)>390.0f &&
               odometry.distance_mm-route_lap_start_mm>1550.0f){
                pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                syslog(LOG_WARNING,"BRANCH_V6 loop exit unconfirmed; stop");break;
            }
            if (route_lap_tracking && route_lap_clear && recovery && recovery_on_curve &&
                 (lap_bl || lap_br) && (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
                  route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE)) {
                route_lap_exit_update(&route_lap_exit, now_hrt,odometry.distance_mm,route_lap_yaw_deg,true,
                    ROUTE_LAP_EXIT_MIN_DEG, ROUTE_LAP_EXIT_CLEAR_US,1500000U,110.0f);
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
                   route_edge_sequence_confirm(&route_seq.blue_ticks,true)){
                    route_seq.state=ROUTE_SEQ_SECOND_BLUE_ACTIVE;route_seq.black_ticks=0;
                }
            }

            if(true && route_seq.state==ROUTE_SEQ_WAIT_T2 &&
               (recovery || !visible || blue_left || blue_right || route_settling ||
                route_cross.status==EDGE_CROSSING)){
                branch_edge_ticks=0;branch_edge_side=0;branch_edge_wait=true;
            }
            /* Color transitions must remain observable during event 3 crossing.
             * Event 4 supersedes the old target without waiting for acquisition. */
            const bool corner_evidence=!recovery && visible &&
                ((!route_settling && route_cross.status != EDGE_CROSSING) ||
                 route_seq.state == ROUTE_SEQ_FIRST_BLUE_ACTIVE);
            if (!corner_evidence) quiet_corner_s=0;
            if (corner_evidence) {
                const unsigned corners_before = route_corner.initial_count;
                route_corner_output_t corner = route_corner_update(&route_corner, route_seq.state, route_yaw, route_yaw_rate, visible, recovery);
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==0U && !route_corner.turning &&
                   odometry.distance_mm>=250.0f && odometry.distance_mm<=900.0f &&
                   fabsf(route_yaw_rate)<5.0f && fabsf(odometry.curvature_per_m)<0.6f &&
                   !blue_left && !blue_right && correct_boundary(
                       classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    float correction=clamp_float(route_corner.continuous_deg-
                        route_corner.reference_deg,-18.0f,18.0f);
                    route_corner.reference_deg=clamp_float(route_corner.reference_deg+correction*dt/(0.30f+dt),-18.0f,18.0f);
                }
                /* A known straight after the first observed corner
                 * provides a local reference independent of integrated yaw
                 * since launch. Require a matched line, low measured rates,
                 * and no branch or recovery before updating. */
                /* A short correction is not a completed corner. A false
                 * turning latch suppresses straight cruise for the rest of the
                 * straight. Release only on sustained observed straight,
                 * low yaw change, and no changes to the corner count/ref. */
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.turning &&
                   route_corner.initial_count<2 && fabsf(route_corner.continuous_deg-route_corner.reference_deg)<30 &&
                   fabsf(route_yaw_rate)<4 && fabsf(odometry.curvature_per_m)<.6f &&
                   !blue_left && !blue_right && correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    quiet_corner_s+=dt;
                    if(quiet_corner_s>=.45f){route_corner.turning=false;route_corner.stable_ticks=0;quiet_corner_s=0;}
                }else quiet_corner_s=0;
                if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   route_corner.initial_count==1U && !route_corner.turning && first_corner_mm>0 &&
                   odometry.distance_mm-first_corner_mm>=150.0f &&
                   odometry.distance_mm-first_corner_mm<=600.0f &&
                   fabsf(route_yaw_rate)<5.0f && fabsf(odometry.curvature_per_m)<0.6f &&
                   !blue_left && !blue_right && correct_boundary(
                      classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    float corr=clamp_float(route_corner.continuous_deg-route_corner.reference_deg,-12,12);
                    route_corner.reference_deg+=corr*dt/(0.5f+dt);
                }
                if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                   odometry.distance_mm>1800 && ((now_hrt/10000U)%100U)==0)
                    syslog(LOG_NOTICE,"CAND_CORNER d=%ld n=%u yaw=%ld ref=%ld turn=%d",
                        (long)odometry.distance_mm,(unsigned)route_corner.initial_count,(long)route_corner.continuous_deg,
                        (long)route_corner.reference_deg,route_corner.turning);
                if(!right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
                    route_corner.initial_count==1U && odometry.distance_mm-first_corner_mm>950.0f &&
                    route_corner.continuous_deg-route_corner.reference_deg>=68.0f &&
                    route_corner.continuous_deg-route_corner.reference_deg<=120.0f &&
                    fabsf(route_yaw_rate)<16.0f && !blue_left && !blue_right &&
                    correct_boundary(classify_line_state(normalized_left,normalized_right),active_right_boundary)){
                    if(++cand_corner_ticks>=6U){route_corner.initial_count=2;route_corner.turning=false;corner.second_90_complete=true;
                        syslog(LOG_NOTICE,"CAND second corner confirmed");}
                }else cand_corner_ticks=0;
                if (corners_before == 0U && route_corner.initial_count == 1U)
                    first_corner_mm = odometry.distance_mm;
                if (corner.final_90_complete) final_corner_mm = odometry.distance_mm;
#if ROUTE_T2_ADAPTIVE_HEADING
                const bool branch_in_window = route_branch_assist_window(&route_branch_assist,
                    route_t2_branch_started,now_hrt,route_t2_branch_start_us,
                    odometry.distance_mm,route_t2_branch_start_mm,ROUTE_T2_ADAPT_MAX_US,
                    ROUTE_T2_ADAPT_MAX_MM,route_yaw);
                route_seq.t2_heading_ready = route_branch_assist_ready(&route_branch_assist,
                    branch_in_window,route_yaw,ROUTE_T2_ADAPT_TARGET_DEG);
#if ROUTE_LATE_BRANCH_ASSIST
                route_late_branch_try_start(&late_branch, route_t2_branch_started,
                    branch_in_window, route_seq.state == ROUTE_SEQ_WAIT_T2,
                    route_seq.t2_black_seen, visible, recovery,
                    course_left, course_right, route_yaw, now_hrt, odometry.distance_mm);
                const bool late_window = route_late_branch_window(&late_branch,
                    now_hrt, odometry.distance_mm, route_yaw);
                route_seq.t2_heading_ready = route_seq.t2_heading_ready &&
                    route_branch_assist_ready(&late_branch.reference, late_window, route_yaw, 18.0f);
#endif
#endif
#if ROUTE_LAP_EXIT_QUALIFY
                if (route_lap_tracking && route_lap_clear &&
                    (route_seq.state == ROUTE_SEQ_WAIT_SECOND_BLUE || route_seq.state == ROUTE_SEQ_SECOND_BLUE_ACTIVE)) {
                    const route_lap_exit_output_t exit = route_lap_exit_update(&route_lap_exit,
                        now_hrt,odometry.distance_mm,route_lap_yaw_deg,lap_bl || lap_br,
                        ROUTE_LAP_EXIT_MIN_DEG,ROUTE_LAP_EXIT_CLEAR_US,
                        1500000U,110.0f);
                    if (exit.expired) route_edge_sequence_expire_exit_blue(&route_seq);
                    route_seq.t5_exit_ready = exit.ready;
                    if(ROUTE_ADAPTIVE_FF_DIAGNOSTICS && (exit.ready || (((now_hrt/10000U)%10U)==0 && (blue_left || blue_right || route_lap_exit.blue_seen))))
                        syslog(LOG_NOTICE,"LAP_DIAG mm=%ld yaw=%ld ready=%d B=%ld D=%ld",
                        (long)(odometry.distance_mm-route_lap_start_mm),(long)route_lap_yaw_deg,
                        exit.ready,(long)course_left,(long)course_right);
#if ROUTE_LAP_EXIT_LEFT_GATE
                    /* On R, the B sensor must still see at least a partial
                     * reflection change at the actual merged-line exit. */
                    route_seq.t5_exit_ready = route_seq.t5_exit_ready &&
                        (course_left <= ROUTE_LAP_EXIT_LEFT_MAX ||
                    (fabsf(route_lap_yaw_deg)>=298.0f && course_left>=70.0f && course_right<=75.0f));
#endif
                }
#endif
                if(route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && route_corner.final_done){
                    corner.final_90_complete= !blue_left && !blue_right &&
                      ((normalized_left<=45 && normalized_right>=70) ||
                       (normalized_right<=45 && normalized_left>=70));
                }
                bool cand_black_qualified=(route_seq.state!=ROUTE_SEQ_FIRST_BLUE_ACTIVE ||
                    odometry.distance_mm-cand_blue_entry_mm>=120.0f);


                /* A color transition is different from a valid physical edge.
                   Require a sustained, clear edge on either side before
                   commanding an edge swap at this first blue junction. */
                if(true && route_seq.state==ROUTE_SEQ_WAIT_T2 &&
                    route_seq.t2_blue_seen && route_seq.t2_black_seen){
                    if(!branch_clear_started){
                        branch_clear_started=true;branch_clear_mm=odometry.distance_mm;
                        branch_clear_us=now_hrt;
                    }
                    int side=0;
                    if(!blue_left && !blue_right){
                        if(course_left<=45 && course_right>=75)side=1;
                        if(course_right<=45 && course_left>=75)side=-1;
                        if(right_boundary && course_left<=25 && course_right>=68 &&
                           course_right-course_left>=55 &&
                           late_branch.reference.reference_valid &&
                           remainderf(route_yaw-late_branch.reference.reference_deg,360.0f)>=12.0f &&
                           route_yaw_rate>=-2.0f)side=1;

                    }
                    if(side!=0 && side==branch_edge_side){
                        if(branch_edge_ticks<3)branch_edge_ticks++;
                    }else branch_edge_ticks=side?1U:0U;
                    branch_edge_side=side;
                    branch_edge_wait=branch_edge_ticks<3;
                    route_seq.t2_heading_ready=route_seq.t2_heading_ready && !branch_edge_wait;
                }
                route_edge_sequence_output_t event={0};
                if(right_boundary && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE &&
                   ff_anchor_event==2U && field_entry_level<2U){
                    route_seq.blue_ticks=0;
                }else
                event = route_edge_sequence_update(&route_seq, now_hrt, corner.second_90_complete, corner.final_90_complete, lap_bl && (!route_lap_tracking || route_lap_clear), lap_br && (!route_lap_tracking || route_lap_clear), cand_black_qualified && color_left.color == COLOR_CLASS_BLACK, cand_black_qualified && color_right.color == COLOR_CLASS_BLACK);
                if (event.edge_changed) {
                    if(event.event_number==3){cand_blue_entry_mm=odometry.distance_mm;cand_blue_entry_yaw=route_yaw;}
                    ff_anchor_mm=odometry.distance_mm;
                    ff_anchor_event=event.event_number;ff_trim=1.0f;ff_fit_ticks=0;
                    if(event.event_number==2U){
                        field_entry_level=0;field_entry_yaw=route_yaw;
                        field_entry_enc=course_sign*odometry.heading_rad*ODOM_RAD_TO_DEG;
                        field_entry_us=now_hrt;
                    }
#if ROUTE_DISTANCE_SWITCH
                    if (event.event_number == 5U || event.event_number == 6U)
                        route_distance_switch_start(&route_distance_switch,now_hrt,odometry.distance_mm);
#endif
#if ROUTE_T2_ADAPTIVE_HEADING
                    if (event.event_number == 1)
                        route_branch_assist_reference(&route_branch_assist,route_yaw);
#endif
                    if (event.event_number == 4) {
                        route_lap_tracking = true;
                        route_lap_clear = false;
#if ROUTE_LAP_EXIT_QUALIFY
                        route_lap_exit_reset(&route_lap_exit);
                        route_seq.t5_exit_ready = false;
#endif
                        route_lap_start_mm = odometry.distance_mm;
                        route_lap_last_deg = route_yaw;
                        route_lap_yaw_deg = 0.0f;
                    } else if (event.event_number == 5) {
                        route_lap_tracking = false;
                    }
                    const bool retarget = route_cross.status == EDGE_CROSSING;
                    syslog(LOG_NOTICE,"ROUTE event_time_ms=%lu retarget=%d B=%ld D=%ld",
                        (unsigned long)((now_hrt-run_start_hrt)/1000U), retarget ? 1 : 0,
                        (long)normalized_left, (long)normalized_right);
                    if (ROUTE_PARTIAL_34 && (event.event_number == 3 || event.event_number == 4)) {
                        if (event.event_number == 3) {
                            route_partial = true;
                            route_partial_start = now_hrt;
                            route_partial_sign = route_active_right_boundary(right_boundary,event.edge) ? 1.0f : -1.0f;
                        } else {
                            route_partial = route_partial_continue(route_partial, now_hrt,
                                route_partial_start, ROUTE_PARTIAL_MIN_HOLD_US);
                        }
                        syslog(LOG_NOTICE,"ROUTE partial event=%u",(unsigned)event.event_number);
                    } else if (ROUTE_MERGE_34 && (event.event_number == 3 || event.event_number == 4)) {
                        /* Keep the acquired edge; the two logical toggles cancel.
                         * This experimental variant tests whether a physical
                         * crossing is necessary at this junction at all. */
                        syslog(LOG_NOTICE,"ROUTE merged event=%u",(unsigned)event.event_number);
                    } else {
                        edge_cross_start(&route_cross, route_active_right_boundary(right_boundary,event.edge), now_hrt, odometry.distance_mm);
                        crossing_event = event.event_number;
                    }
                    syslog(LOG_NOTICE,"ROUTE event_absolute_us=%lu",(unsigned long)now_hrt);
                    syslog(LOG_NOTICE,"ROUTE event=%u target_right=%d", (unsigned)event.event_number, route_cross.target_right);
                }
            }
            /* First blue junction: only while the qualified entry is visible
             * and before the black-clear anchor. Never re-arm on a later mark. */
            if (ROUTE_T2_COLOR_ANCHOR && (ROUTE_T2_BRANCH_BIAS_DPS != 0.0f || ROUTE_T2_ADAPTIVE_HEADING) &&
                route_seq.state == ROUTE_SEQ_WAIT_T2 && route_seq.t2_blue_seen &&
                !route_seq.t2_black_seen) {
                if (!route_t2_branch_started) {
                    route_t2_branch_started = true;
                    route_t2_branch_start_us = now_hrt;
                    route_t2_branch_start_mm = odometry.distance_mm;
#if ROUTE_T2_ADAPTIVE_HEADING && ROUTE_LATE_BRANCH_ASSIST
                    route_branch_assist_reference(&late_branch.reference, route_yaw);
#endif
                }
                if ((blue_left || blue_right) && visible && !recovery &&
                    (uint32_t)(now_hrt - route_t2_branch_start_us) < ROUTE_T2_BRANCH_MAX_US &&
                    fabsf(odometry.distance_mm - route_t2_branch_start_mm) < ROUTE_T2_BRANCH_MAX_MM) {
                    route_t2_branch_bias = ROUTE_T2_BRANCH_BIAS_DPS;
                }
            }
#if ROUTE_T2_ADAPTIVE_HEADING
            if (ROUTE_T2_COLOR_ANCHOR) {
                const bool branch_in_window = route_branch_assist_window(&route_branch_assist,
                    route_t2_branch_started,now_hrt,route_t2_branch_start_us,
                    odometry.distance_mm,route_t2_branch_start_mm,ROUTE_T2_ADAPT_MAX_US,
                    ROUTE_T2_ADAPT_MAX_MM,route_yaw);
                const float correction = route_branch_assist_bias(&route_branch_assist,
                    branch_in_window,route_seq.state == ROUTE_SEQ_WAIT_T2,
                    route_seq.t2_blue_seen,route_seq.t2_black_seen,ROUTE_T2_ADAPT_BLUE,
                    visible,recovery,route_yaw,ROUTE_T2_ADAPT_TARGET_DEG,
                    ROUTE_T2_ADAPT_KP,ROUTE_T2_ADAPT_MAX_DPS);
                route_t2_branch_bias = fminf(route_t2_branch_bias,correction);
#if ROUTE_LATE_BRANCH_ASSIST
                const bool late_window = route_late_branch_window(&late_branch,
                    now_hrt, odometry.distance_mm, route_yaw);
                const float late_correction = route_branch_assist_bias(&late_branch.reference,
                    late_window, route_seq.state == ROUTE_SEQ_WAIT_T2,
                    route_seq.t2_blue_seen, route_seq.t2_black_seen, false,
                    visible, recovery, route_yaw, 18.0f, 5.0f, 40.0f);
                route_t2_branch_bias = fminf(route_t2_branch_bias, late_correction);
#endif
            }
#endif
            if (route_partial) {
                if (!visible || recovery || (uint32_t)(now_hrt-route_partial_start) >= ROUTE_PARTIAL_MAX_US ||
                    (normalized_left <= 45 && normalized_right <= 45)) {
                    route_partial = false;
                } else {
                    route_bias = route_partial_sign * ROUTE_PARTIAL_BIAS_DPS;
                }
            }
#if ROUTE_OVERLAP_ENTRY_ASSIST
            if (route_overlap_entry_update(&overlap_entry, route_lap_tracking, route_lap_clear,
                route_seq.state == ROUTE_SEQ_WAIT_SECOND_BLUE, visible, recovery, now_hrt,
                odometry.distance_mm, route_lap_start_mm, route_lap_yaw_deg, route_yaw_rate,
                course_left, course_right)) route_t2_branch_bias += 45.0f;
#endif
#if ROUTE_FINAL_DARK_BLUE_ASSIST
            exit_blue_window=false;
            if (route_seq.state==ROUTE_SEQ_DONE && route_cross.status==EDGE_ACQUIRED && !route_settling) {
                if(!exit_blue_started && !blue_left && !blue_right && visible && !recovery && course_left<=45 && course_right>=70 && fabsf(route_yaw_rate)<5.0f){
                    if(exit_ref_ticks<10U)++exit_ref_ticks;
                    if(exit_ref_ticks>=10U){exit_ref_valid=true;exit_ref_yaw=route_yaw;}
                }else if(!exit_blue_started)exit_ref_ticks=0;
                if (!exit_blue_started && exit_ref_valid && visible && !recovery && blue_left && blue_right && course_left<=60.0f && course_right<=55.0f){
                    if(++exit_blue_ticks>=3U){exit_blue_started=true;exit_blue_us=now_hrt;exit_blue_mm=odometry.distance_mm;}
                }else if(!exit_blue_started)exit_blue_ticks=0;
                if(exit_blue_started && visible && !recovery && (uint32_t)(now_hrt-exit_blue_us)<2000000U && fabsf(odometry.distance_mm-exit_blue_mm)<145.0f){
                    exit_blue_window=true;
                    const float delta=remainderf(route_yaw-exit_ref_yaw,360.0f);
                    route_t2_branch_bias+=fminf(45.0f,fmaxf(0.0f,(delta-2.0f)*3.0f));
                }
            }
#endif

            if(true && route_seq.state==ROUTE_SEQ_WAIT_T2 && branch_clear_started){
                float rel=odometry.distance_mm-branch_clear_mm;

                bool arc_evidence=right_boundary && visible && !recovery &&
                    course_left<45 && course_right>=55 &&
                    late_branch.reference.reference_valid &&
                    remainderf(route_yaw-late_branch.reference.reference_deg,360.0f)>=12.0f;
                if(rel>(arc_evidence?165.0f:130.0f) ||
                   (uint32_t)(now_hrt-branch_clear_us)>(arc_evidence?4200000U:3200000U)){

                    pup_motor_brake(motor_left);pup_motor_brake(motor_right);
                    latest_run_end_reason=RUN_END_LINE_LOST;latest_run_end_hrt=now_hrt;
                    syslog(LOG_WARNING,"BRANCH_V6 ambiguous black/blue entry; stop");break;
                }
                /* Only while a line is still optically detectable, no blind
                   feedforward: bias gently toward the intended inward branch
                   while the target edge is emerging. Old-edge tracking and
                   original PID remain active. */
                if(branch_edge_wait && !recovery && visible && !blue_left && !blue_right &&
                   course_left<=45 && course_right<75 &&
                   rel>=0 && rel<80.0f)
                   route_t2_branch_bias=fminf(route_t2_branch_bias,-0.0f);
            }
            route_t2_branch_bias *= course_sign;
            if (route_cross.status == EDGE_CROSSING) {
                uint32_t gap_us = route_cross_gap_for_state(route_seq.state,
                    ROUTE_CROSS_GAP_US, ROUTE_CROSS_SECOND_GAP_US, ROUTE_CROSS_FINAL_GAP_US);
                uint32_t timeout_us=ROUTE_CROSS_TIMEOUT_US;
                float limit_mm=ROUTE_CROSS_MAX_MM, cross_bias=ROUTE_CROSS_BIAS_DPS;
                /* Retain line-visibility and timeout checks, and keep the
                 * original three-sample target-edge acquisition. */
                if (crossing_event == 1U) {
                    limit_mm += LR_CROSS1_EXTRA_MM; timeout_us += LR_CROSS1_EXTRA_US;
                    cross_bias = LR_CROSS1_BIAS;
                    /* On a brief all-white sample at this observed crossing, retain the
                     * ordinary low-speed recovery; never count the crossing until
                     * three real target-edge samples, and never reset total bounds. */
                    gap_us = 450000U;
                    /* Bound extended first-edge acquisition on L. The
                     * real target edge still must be observed three times. */
                    if(!right_boundary){gap_us=750000U;timeout_us+=400000U;limit_mm+=20.0f;}
                } else if (crossing_event == 2U) {
                    limit_mm += LR_CROSS2_EXTRA_MM; timeout_us += LR_CROSS2_EXTRA_US;
                    cross_bias = LR_CROSS2_BIAS;
                    gap_us = LR_CROSS2_GAP;
                } else if (crossing_event == 8U) {
                    limit_mm += LR_CROSS8_EXTRA_MM; timeout_us += LR_CROSS8_EXTRA_US;
                    cross_bias = LR_CROSS8_BIAS;
                    gap_us = 700000U; timeout_us += 750000U;
                }
                if (visible && !recovery) {
                    const bool source_edge = route_cross.target_right ?
                        normalized_right <= 45 && normalized_left >= 70 :
                        normalized_left <= 45 && normalized_right >= 70;
                    const uint32_t elapsed = now_hrt-route_cross.start_us;
                    if (source_edge && crossing_event == 1U && elapsed >= LR_CROSS1_LATE_US)
                        cross_bias = LR_CROSS1_LATE_BIAS;
                    if (source_edge && crossing_event == 2U && elapsed >= LR_CROSS2_LATE_US)
                        cross_bias = LR_CROSS2_LATE_BIAS;
                }
#if ROUTE_ARC_VISIBILITY_EXPERIMENT
                if (route_seq.state == ROUTE_SEQ_WAIT_FINAL_90) {
                    gap_us=ARC_CROSS7_GAP;
                    limit_mm=ARC_CROSS7_MM;
                    timeout_us=ARC_CROSS7_US;
                    if (visible && !recovery) {
                        const bool source = route_cross.target_right ?
                            normalized_right<=45 && normalized_left>=70 :
                            normalized_left<=45 && normalized_right>=70;
                        if (source && (uint32_t)(now_hrt-route_cross.start_us)>=ARC_CROSS7_LATE_US)
                            cross_bias=ARC_CROSS7_BIAS;
                    }
                }
#endif
                route_bias = edge_cross_update_gap(&route_cross, now_hrt, odometry.distance_mm,
                    normalized_left, normalized_right, visible && !recovery, timeout_us,
                    limit_mm, cross_bias, gap_us);
                if (route_cross.status == EDGE_ACQUIRED) {
                    /* This transition is reached only after three target-edge
                     * observations. Partial/merged logical events never beep. */
                    if (route_cross_completed(active_right_boundary, route_cross.target_right)) {
                        ++latest_crossing_count;
                        if (crossing_event >= 1U && crossing_event <= 8U)
                            latest_crossing_mask |= 1U << (crossing_event - 1U);
                        hub_speaker_play_tone(1175, SOUND_MANUAL_STOP);
                        cross_tone.active = true;
                        cross_tone.start_us = now_hrt;
                        syslog(LOG_NOTICE, "ROUTE crossing_confirmed event=%u from=%s to=%s tone=1",
                            crossing_event, active_right_boundary ? "RIGHT" : "LEFT",
                            route_cross.target_right ? "RIGHT" : "LEFT");
                    }
                    active_right_boundary = route_cross.target_right;
                    route_settling = true;
                    route_settle_start = now_hrt;
                    pid_initialized = false;
                    integral = 0.0f;
                    derivative_filtered = 0.0f;
                    last_reliable_error = 0.0f;
                }
            }
            if (route_cross.status == EDGE_FAILED) {
                latest_run_end_reason = RUN_END_LINE_LOST;
                latest_run_end_hrt = now_hrt;
                syslog(LOG_WARNING,"ROUTE crossing failed; event_state=%d elapsed_ms=%lu travel_mm=%ld B=%ld D=%ld",
                    (int)route_seq.state, (unsigned long)((now_hrt-route_cross.start_us)/1000U),
                    (long)(odometry.distance_mm-route_cross.start_mm), (long)normalized_left,
                    (long)normalized_right);
                syslog(LOG_WARNING,"ROUTE failure sensors visible=%d recovery=%d colors=%d,%d",
                    visible ? 1 : 0, recovery ? 1 : 0,
                    (int)color_left.color, (int)color_right.color);
                break;
            }
        }
#endif
        const float blue_assist_travel_mm =
            odometry.distance_mm - blue_branch_start_distance_mm;
        const bool blue_assist_active =
            blue_branch_direction != 0.0f &&
            blue_assist_travel_mm < blue_branch_assist_distance_mm;
        if ((blue_left || blue_right) && !blue_assist_active &&
            !route_enabled &&
            !blue_branch_right_exit_event_lockout &&
            odometry.distance_mm - blue_branch_last_trigger_distance_mm >=
                BLUE_BRANCH_REARM_MM) {
            /* Both sensors may see the same physical blue junction mark in
             * succession. Re-arm by travelled distance, not a short time gap,
             * so one mark cannot reverse the steering command repeatedly. */
            blue_branch_direction = blue_left != blue_right ?
                (blue_left ? -1.0f : 1.0f) :
                (right_boundary ? -1.0f : 1.0f);
            ++blue_branch_event_count;
#if BLUE_BRANCH_REPEAT_EVENT45_DISABLE_STEER
            /* The first exit choice is event 3. Events 4 and 5 are repeated
             * blue detections while circling the small loop; preserve their
             * event count/diagnostics but do not steer back into another lap.
             * Event 6 remains active for the later outer-exit junction. */
            if (blue_branch_event_count == 4U ||
                blue_branch_event_count == 5U) {
                blue_branch_direction = 0.0f;
            }
#endif
#if BLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER
            /* A/B: after the first exit decision (event 3), ignore later
             * blue-junction feed-forward. PID line feedback remains active. */
            if (blue_branch_event_count > 3U) {
                blue_branch_direction = 0.0f;
            }
#endif
            /* First-pass right exit polarity is a host A/B parameter. */
            if (blue_branch_event_count == 3U && right_boundary) {
                blue_branch_direction *= BLUE_BRANCH_RIGHT_EXIT_POLARITY;
#if BLUE_BRANCH_RIGHT_EXIT_EVENT_LOCKOUT
                blue_branch_right_exit_event_lockout = true;
#endif
            }
#if BLUE_BRANCH_RIGHT_EVENT6_DISABLE_STEER
            /* A/B isolation: keep event 6 visible in diagnostics, but remove
             * only its feed-forward steering. Ordinary line PID stays active. */
            if (blue_branch_event_count == 6U && right_boundary) {
                blue_branch_direction = 0.0f;
            }
#endif
#if BLUE_BRANCH_LEFT_EVENT6_DISABLE_STEER
            /* Mirrored A/B: suppress only event-6 assist on the left route. */
            if (blue_branch_event_count == 6U && !right_boundary) {
                blue_branch_direction = 0.0f;
            }
#endif
            /* On the mirrored right route, event 3 is the FIRST pass at
             * the small-loop exit connector. If the branch is missed, the
             * robot loops around and detects this same mark again as events
             * 4, 5, ...; therefore the extended assist must be applied on
             * event 3, not after another lap. */
            blue_branch_active_steer_dps =
                (blue_branch_event_count == 3U && right_boundary) ?
                    BLUE_BRANCH_RIGHT_EXIT_STEER_DPS : BLUE_BRANCH_STEER_DPS;
            blue_branch_heading_hold =
                (blue_branch_event_count == 3U);
            if (blue_branch_heading_hold) {
                /* Odometry is reset to zero at the route start. The
                 * right exit from marker 6 toward marker 7 is about +23 deg
                 * relative to that initial heading, not +23 deg from the
                 * instantaneous heading at blue detection. */
                blue_branch_target_heading_rad =
                    (right_boundary ?
                        BLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG :
                        BLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG) /
                    ODOM_RAD_TO_DEG;
            }
            if (blue_branch_event_count == 3U && !right_boundary) {
                blue_branch_direction *= BLUE_BRANCH_LEFT_EXIT_POLARITY;
            }
            blue_branch_assist_distance_mm =
                (blue_branch_event_count == 3U && right_boundary) ?
                    BLUE_BRANCH_RIGHT_EXIT_ASSIST_MM :
                (blue_branch_event_count == 3U && !right_boundary) ?
                    BLUE_BRANCH_LEFT_EXIT_ASSIST_MM : BLUE_BRANCH_ASSIST_MM;
            blue_branch_start_distance_mm = odometry.distance_mm;
            blue_branch_last_trigger_distance_mm = odometry.distance_mm;
            syslog(LOG_NOTICE,
                   "BLUE BRANCH detected event=%u B=%d D=%d dir=%ld odo=%ld",
                   blue_branch_event_count, blue_left ? 1 : 0,
                   blue_right ? 1 : 0, (long)blue_branch_direction,
                   (long)odometry.distance_mm);
        }
        float blue_branch_steering = 0.0f;
        if (blue_branch_direction != 0.0f) {
            const float blue_assist_distance =
                odometry.distance_mm - blue_branch_start_distance_mm;
            if (blue_assist_distance < blue_branch_assist_distance_mm) {
                if (blue_branch_heading_hold) {
                    float heading_error = odometry.heading_rad -
                        blue_branch_target_heading_rad;
                    while (heading_error > ODOM_PI) heading_error -= 2.0f * ODOM_PI;
                    while (heading_error < -ODOM_PI) heading_error += 2.0f * ODOM_PI;
                    blue_branch_steering = clamp_float(
                        BLUE_BRANCH_RIGHT_EXIT_HEADING_KP * heading_error,
                        -blue_branch_active_steer_dps,
                        blue_branch_active_steer_dps);
                } else {
                    blue_branch_steering =
                        blue_branch_direction * blue_branch_active_steer_dps;
                }
            } else {
                syslog(LOG_NOTICE,
                       "BLUE BRANCH assist complete distance_mm=%ld",
                       (long)blue_assist_distance);
                blue_branch_direction = 0.0f;
                blue_branch_heading_hold = false;
            }
        }

#if BLUE_BRANCH_EXIT_SWAP_ON_OPPOSITE
        if (!exit_boundary_swapped && blue_branch_event_count == 3U) {
            exit_boundary_swap_pending = true;
        }
#else
        if (!exit_boundary_swapped &&
            blue_branch_event_count == 3U &&
            (odometry.distance_mm - blue_branch_start_distance_mm) >=
                BLUE_BRANCH_EXIT_BOUNDARY_SWAP_MM) {
            active_right_boundary = !right_boundary;
            exit_boundary_swapped = true;
            boundary_ticks = 0U;
            pending_side = 0;
            pending_side_ticks = 0U;
            pid_initialized = false;
            integral = 0.0f;
            derivative_filtered = 0.0f;
            syslog(LOG_NOTICE,
                   "BOUNDARY SWAP event=3 from=%s to=%s delta_mm=%ld",
                   right_boundary ? "RIGHT" : "LEFT",
                   active_right_boundary ? "RIGHT" : "LEFT",
                   (long)(odometry.distance_mm - blue_branch_start_distance_mm));
        }
#endif
#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_ARC_VISIBILITY_EXPERIMENT
        /* After the second boundary acquisition and before the first blue,
         * keep partial dark samples from masking outward arc drift. The
         * branch detectors above retain the original adaptive readings. */
        if (route_enabled && route_seq.state == ROUTE_SEQ_WAIT_FIRST_BLUE &&
            route_cross.status == EDGE_ACQUIRED && !route_settling &&
            !blue_left && !blue_right && ARC_BLACK_CAP < 1.0f) {
            const float black_l = fminf(adaptive_black_left,
                saved_calibration.black_left + ARC_BLACK_CAP *
                (saved_calibration.white_left - saved_calibration.black_left));
            const float black_r = fminf(adaptive_black_right,
                saved_calibration.black_right + ARC_BLACK_CAP *
                (saved_calibration.white_right - saved_calibration.black_right));
            normalized_left = normalize_reflection(
                (int32_t)(filtered_left + 0.5f),
                (int32_t)(black_l + 0.5f), (int32_t)(adaptive_white_left + 0.5f));
            normalized_right = normalize_reflection(
                (int32_t)(filtered_right + 0.5f),
                (int32_t)(black_r + 0.5f), (int32_t)(adaptive_white_right + 0.5f));
        }
#endif
        const line_state_t line_state = classify_line_state(normalized_left, normalized_right);
        set_line_status_light(line_state, active_right_boundary);
        const float sign = (active_right_boundary ? -1.0f : 1.0f) * LINE_STEERING_POLARITY;
        /* Edge-following target: for LEFT mode B must remain white and D
         * dark, placing the physical line edge between the two sensors.
         * Keep this explicit rather than treating the black stripe center as
         * the target. The signed mean-reflectance error is the edge offset. */
        float error = sign * ((normalized_left + normalized_right) - 100.0f) * 0.5f;

        /* An identical BOTH_WHITE/BOTH_DARK reading may result from either
         * physical side. Preserve the most recent asymmetric evidence,
         * including the opposite boundary, rather than mapping the state to
         * a fixed direction based on L/R mode. */
        int observed_side = 0;
        if (line_state == LINE_STATE_RIGHT_EDGE) observed_side = 1;
        else if (line_state == LINE_STATE_LEFT_EDGE) observed_side = -1;
        else if (line_state == LINE_STATE_TRANSITION &&
                 fabsf(normalized_left - normalized_right) >= LINE_SIDE_MIN_CONTRAST) {
            observed_side = normalized_left > normalized_right ? 1 : -1;
        }
        /* Require 3 consistent asymmetric observations before accepting
         * a side flip. The 30 ms reflection filter is not sufficient to
         * reject isolated false black/white edge classifications. */
        if (observed_side == 0) {
            pending_side = 0;
            pending_side_ticks = 0U;
        } else if (observed_side != pending_side) {
            pending_side = observed_side;
            pending_side_ticks = 1U;
        } else if (pending_side_ticks < LINE_SIDE_OBSERVE_TICKS) {
            pending_side_ticks++;
        }
        if (observed_side != 0 &&
            pending_side_ticks >= LINE_SIDE_OBSERVE_TICKS) {
            line_side = observed_side;
            line_side_hrt = now_hrt;
            line_side_distance_mm = odometry.distance_mm;
            line_side_heading_rad = odometry.heading_rad;
            /* Complete black/white edge is stronger evidence than a
             * partial transition. Never infer side from both-white/dark. */
            line_side_evidence =
                (line_state == LINE_STATE_LEFT_EDGE ||
                 line_state == LINE_STATE_RIGHT_EDGE) ? 100.0f :
                clamp_float(40.0f + 0.6f * fabsf(
                    normalized_left - normalized_right), 40.0f, 85.0f);
        }
#if BLUE_BRANCH_EXIT_SWAP_ON_OPPOSITE
        /* Do not flip the target before physically crossing the stripe.
         * Wait until the opposite black/white edge is stable for the same
         * multi-tick qualification used by lateral-side estimation. */
        const bool opposite_original_edge =
            line_state == (right_boundary ? LINE_STATE_RIGHT_EDGE : LINE_STATE_LEFT_EDGE);
        if (exit_boundary_swap_pending && !exit_boundary_swapped &&
            opposite_original_edge &&
            pending_side_ticks >= LINE_SIDE_OBSERVE_TICKS) {
            active_right_boundary = !right_boundary;
            exit_boundary_swapped = true;
            exit_boundary_swap_pending = false;
            boundary_ticks = 0U;
            pid_initialized = false;
            integral = 0.0f;
            derivative_filtered = 0.0f;
            last_reliable_error = 0.0f;
            syslog(LOG_NOTICE,
                   "BOUNDARY SWAP CONFIRMED event=3 from=%s to=%s odo=%ld",
                   right_boundary ? "RIGHT" : "LEFT",
                   active_right_boundary ? "RIGHT" : "LEFT",
                   (long)odometry.distance_mm);
        }
#endif
        const bool matched = correct_boundary(line_state, active_right_boundary);
        const bool opposite = line_state == (active_right_boundary ? LINE_STATE_RIGHT_EDGE : LINE_STATE_LEFT_EDGE);
        float side_heading_change = odometry.heading_rad - line_side_heading_rad;
        while (side_heading_change > ODOM_PI) side_heading_change -= 2.0f * ODOM_PI;
        while (side_heading_change < -ODOM_PI) side_heading_change += 2.0f * ODOM_PI;
        const float side_age_ratio =
            line_side_hrt != 0U ?
            (float)((uint32_t)(now_hrt - line_side_hrt)) /
                (float)RECOVERY_HISTORY_US : 1.0f;
        const float side_distance_ratio =
            fabsf(odometry.distance_mm - line_side_distance_mm) /
                LINE_SIDE_MAX_MM;
        const float side_heading_ratio =
            fabsf(side_heading_change * ODOM_RAD_TO_DEG) /
                LINE_SIDE_MAX_HEADING_DEG;
        const float max_side_uncertainty = fmaxf(side_age_ratio,
            fmaxf(side_distance_ratio, side_heading_ratio));
        const float side_confidence = line_side != 0 ?
            line_side_evidence *
            clamp_float(1.0f - max_side_uncertainty, 0.0f, 1.0f) : 0.0f;
        const bool side_confident =
            side_confidence >= LINE_SIDE_SOFT_CONFIDENCE;
        if (matched) {
            if (boundary_ticks < RECOVERY_CONFIRM_TICKS) ++boundary_ticks;
        } else {
            boundary_ticks = 0;
        }
        bool can_rejoin = matched && boundary_ticks >= RECOVERY_CONFIRM_TICKS;
#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_RECOVERY_OPPOSITE_REJOIN
        if (route_enabled && recovery && opposite &&
            pending_side_ticks >= LINE_SIDE_OBSERVE_TICKS) {
            /* Reacquire the line, not necessarily the requested edge. The
             * normal signed opposite-edge error then restores the target. */
            can_rejoin = true;
        }
#endif
#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_PARTIAL_FINAL_REJOIN
        if (route_partial_rejoin_ready(route_enabled && route_partial_rejoin_phase(
                route_seq.state == ROUTE_SEQ_DONE, ROUTE_PRE_FINAL_REJOIN,
                route_seq.state == ROUTE_SEQ_WAIT_FINAL_90, route_cross.status == EDGE_ACQUIRED,
                route_settling),
                recovery, now_hrt, recovery_start, line_state == LINE_STATE_TRANSITION,
                side_confident, pending_side_ticks, LINE_SIDE_OBSERVE_TICKS,
                pending_side, line_side, normalized_left, normalized_right)) {
            can_rejoin = true;
        }
#endif
        if (can_rejoin && recovery) {
            recovery = false;
            recovery_soft = false;
            recovery_resume_hrt = now_hrt;
            recovery_back_started = false;
            previous_steering = 0.0f;
            pid_initialized = false;
            integral = 0.0f;
            derivative_filtered = 0.0f;
            loss_confirm_ticks = 0U;
            syslog(LOG_NOTICE, "BOUNDARY reacquired");
        }
        /* Brief lighting disturbances should not instantly start recovery.
         * Require several consecutive invalid boundary observations. */
        /* A persistently symmetric transition is no better than losing
         * the boundary: avoid driving straight forever on uninformative
         * 45..70 readings. */
        float center_lap=-route_lap_yaw_deg;
        bool center_phase=route_enabled && route_lap_tracking &&
          route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
          route_cross.status==EDGE_ACQUIRED && !route_settling && !route_partial &&
          odometry.distance_mm-route_lap_start_mm>=230.0f &&
          center_lap>=40.0f && center_lap<245.0f &&
          !recovery && recovery_resume_hrt==0U && !blue_left && !blue_right;
        float center_mix=center_phase?fminf(clamp_float((center_lap-40.0f)/25.0f,0,1),
            clamp_float((245.0f-center_lap)/30.0f,0,1)):0.0f;
        /* In this known single-line curve the two sensors may straddle
         * the stripe. Evidence requires a dark shoulder or two measured
         * grays distinct from calibrated white; white/white stays lost. */
        float center_min=fminf(normalized_left,normalized_right);
        float center_max=fmaxf(normalized_left,normalized_right);
        bool center_evidence=center_phase && center_max>=45.0f &&
            (center_min<65.0f || (center_min<85.0f && center_max<87.0f)) &&
            (normalized_left+normalized_right)<170.0f;
        float width_rel=0, width_window=0;
        if(route_enabled && route_cross.status!=EDGE_CROSSING && !route_settling &&
           !route_partial && !route_corner.turning && !blue_left && !blue_right &&
           !recovery && !blue_assist_active){
            if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U){
                width_rel=odometry.distance_mm;
                width_window=fminf(clamp_float((width_rel-180)/200,0,1),clamp_float((1050-width_rel)/300,0,1));
            }else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U && first_corner_mm>0){
                width_rel=odometry.distance_mm-first_corner_mm;
                width_window=fminf(clamp_float((width_rel-180)/200,0,1),clamp_float((800-width_rel)/250,0,1));
            }else if(route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen){
                width_rel=odometry.distance_mm-lr_last_blue_mm;
                width_window=clamp_float((width_rel-100)/220,0,1);
            }
        }
        bool width_seen=width_window>0 && center_max>=40 &&
            (center_min<65 || (center_min<85 && center_max<87)) &&
            normalized_left+normalized_right<170;
        const bool transition_uncertain =
            line_state == LINE_STATE_TRANSITION &&
            fabsf(normalized_left - normalized_right) < LINE_SIDE_MIN_CONTRAST && !((center_evidence && center_mix>.35f) || (width_seen && width_window>.35f));
        if (transition_uncertain) {
            if (transition_uncertain_ticks < LINE_TRANSITION_HOLD_TICKS)
                transition_uncertain_ticks++;
        } else {
            transition_uncertain_ticks = 0U;
        }
        /* BOTH_WHITE is the explicit line-absent signature. BOTH_DARK is
         * ambiguous (the stripe may cover both sensors), so it must not by
         * itself trigger recovery. Keep the last reliable steering error
         * and the existing reduced-speed cap while both sensors are dark. */
        const bool both_dark_uncertain = line_state == LINE_STATE_BOTH_DARK;
        /* At the known right-route small-loop exit, the line markings merge
         * and both sensors can briefly see white. Permit only the remaining
         * bounded first-pass event-3 assist distance at reduced speed; line
         * feedback resumes immediately when the edge becomes observable. */
        const bool blue_junction_override =
            right_boundary && blue_branch_event_count == 3U &&
            blue_assist_active &&
            (line_state == LINE_STATE_BOTH_WHITE || transition_uncertain);
        const bool boundary_lost =
            !blue_junction_override &&
            ((line_state == LINE_STATE_BOTH_WHITE && !((center_evidence && center_mix>.35f) || (width_seen && width_window>.35f))) ||
             transition_uncertain_ticks >= LINE_TRANSITION_HOLD_TICKS);
        if (!boundary_lost) {
            loss_confirm_ticks = 0U;
        } else if (loss_confirm_ticks < LINE_LOSS_CONFIRM_TICKS) {
            loss_confirm_ticks++;
        }
        /* Do not manufacture a large PID turn from symmetric sensor states.
         * Brief uncertainty uses the last reliable signed error. */
        if (opposite) {
            /* The line has crossed to the opposite sensor. This is a signed
             * lateral error, not a lost line: steer back using sensor contrast
             * instead of entering the slow pivot/recovery state. */
            error = 0.5f * (normalized_left - normalized_right);
            last_reliable_error = error;
        } else if (matched) {
            last_reliable_error = error;
        } else if (boundary_lost || transition_uncertain || both_dark_uncertain) {
            error = last_reliable_error;
        } else if (blue_junction_override) {
            error = last_reliable_error;
        }
        /* Experimental distance observer: never override crossing/colour,
         * lost-line, junction and recovery behaviours. */
        const bool dist_gate=route_enabled && !recovery && !opposite &&
           !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
           !blue_left && !blue_right && !blue_assist_active &&
           route_cross.status!=EDGE_CROSSING && !route_settling && !route_partial &&
           fabsf(odometry.curvature_per_m)<0.9f &&
           fabsf(odometry.encoder_yaw_rate_deg_s)<16.0f;
        route_distance_observation_t spatial={0};
        if(!dist_gate)route_temporal_reset(&temporal_state);
        if(dist_gate){
            ++dist_eligible;
            spatial=route_distance_observe(normalized_left,normalized_right,active_right_boundary);
            if(spatial.valid)++dist_valid;
            if(spatial.near_edge)++dist_near;
            route_distance_observation_t history_obs=spatial;
            float history_yaw=odometry.heading_rad*ODOM_RAD_TO_DEG;
#if ROUTE_IMU_HEADING
            history_yaw=route_heading.yaw_deg;
            if(route_heading.gyro_used)++temporal_gyro;
#endif
            route_temporal_result_t temporal=route_temporal_update(&temporal_state,
                true,history_obs,active_right_boundary,odometry.distance_mm,history_yaw,dt);
            if(temporal.tracking)++temporal_tracking;
            if(temporal.valid)++temporal_valid;
            if(temporal.restarted)++temporal_restart;
            if(!spatial.valid && temporal.valid && 0.250f>0.0f){
                float target=active_right_boundary?-12.0f:12.0f;
                float temporal_error=4.0f*(temporal.center-target)*LINE_STEERING_POLARITY;
                error+=0.250f*clamp_float(temporal_error-error,-16.0f,16.0f);
                ++temporal_borrowed;
                if(matched)last_reliable_error=error;
            }
            /* Heading feedback only if the full feasible angular interval is
             * narrow and the offset also remains bounded; do not assume a
             * known line orientation. Experimental sign: positive leftward
             * heading needs positive (rightward) steering correction. */
            if(0 && temporal.valid && temporal.heading_hi-temporal.heading_lo<5.0f){
                float heading_mid=(temporal.heading_lo+temporal.heading_hi)*.5f;
                error+=clamp_float(heading_mid*.4f,-4.0f,4.0f)*LINE_STEERING_POLARITY;
                ++temporal_heading;
            }
            if(spatial.valid && 0.500f>0.0f){
                const float target=active_right_boundary?-12.0f:12.0f;
                float spatial_error=4.0f*(spatial.center_mm-target)*LINE_STEERING_POLARITY;
                error+= 0.500f*clamp_float(spatial_error-error,-16.0f,16.0f);
                ++dist_applied;
                if(matched)last_reliable_error=error;
            }
        }
        if (!recovery && loss_confirm_ticks >= LINE_LOSS_CONFIRM_TICKS) {
            recovery = true;
            recovery_on_curve = fabsf(odometry.encoder_yaw_rate_deg_s) > ODOM_YAW_RATE_THRESHOLD ||
                fabsf(odometry.curvature_per_m) > 0.8f;
            recovery_start = now_hrt;
            recovery_distance = odometry.distance_mm;
            recovery_back_started = false;
            recovery_back_start_mm = odometry.distance_mm;
            /* Soft re-entry is useful only for white/dark side deviations
             * with a recently confirmed correct boundary. Crossing over to
             * the opposite edge is handled by the stronger search immediately. */
            /* Only allow forward soft-recovery when the line side is
             * actually observable or remains plausible from recent motion.
             * Opposite boundary means it is on the OTHER side. */
            recovery_soft = !opposite && side_confident &&
                (line_state == LINE_STATE_BOTH_WHITE ||
                 line_state == LINE_STATE_BOTH_DARK ||
                 transition_uncertain);
            recovery_hard_start = recovery_soft ? 0U : now_hrt;
            if (recovery_on_curve) {
                /* Preserve the actual corner direction at the instant of loss;
                 * stale lateral-side estimates can point the search outward. */
                /* Encoder yaw is right-minus-left; recovery command is left-minus-right. */
                recovery_direction = odometry.encoder_yaw_rate_deg_s >= 0.0f ? -1.0f : 1.0f;
            } else if (side_confidence >= LINE_SIDE_SCAN_CONFIDENCE) {
                recovery_direction = (float)line_side;
            } else {
                recovery_direction = sign;
            }
            if (recovery_on_curve) {
                /* Curved-line loss uses a rolling, direction-preserving arc;
                 * avoid brake/pivot/reverse which repeatedly loses the edge. */
                recovery_soft = false;
                recovery_hard_start = now_hrt;
            }
            pid_initialized = false;
            syslog(LOG_NOTICE,
                   "BOUNDARY recovery LS=%s side=%d conf=%ld curve=%d dir=%ld",
                   line_state_name(line_state), line_side,
                   (long)side_confidence, recovery_on_curve ? 1 : 0,
                   (long)recovery_direction);
        }
        float focus_mid_rel=odometry.distance_mm-first_corner_mm;
        float focus_post_rel=odometry.distance_mm-lr_last_blue_mm;
        float focus_window=0.0f;
        bool focus_mid=route_enabled && !right_boundary && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
          route_corner.initial_count==1U && first_corner_mm>0 && !route_corner.turning &&
          focus_mid_rel>=100.0f && focus_mid_rel<1250.0f;
        bool focus_final=route_enabled && route_seq.state==ROUTE_SEQ_DONE && route_cross.status==EDGE_ACQUIRED &&
          final_corner_mm>0 && lr_final_blue_seen && focus_post_rel>=65.0f && focus_post_rel<880.0f;
        if(focus_mid)focus_window=fminf(clamp_float((focus_mid_rel-100.0f)/120.0f,0,1),
                                  clamp_float((1250.0f-focus_mid_rel)/240.0f,0,1));
        if(focus_final)focus_window=fminf(clamp_float((focus_post_rel-65.0f)/100.0f,0,1),
                                    clamp_float((880.0f-focus_post_rel)/260.0f,0,1));
        bool focus_visible=focus_window>0 && !recovery && recovery_resume_hrt==0U &&
          !route_settling && !route_partial && !blue_left && !blue_right && !blue_junction_override &&
          !opposite && !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
          route_cross.status!=EDGE_CROSSING &&
          (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>=40.0f &&
          fabsf(odometry.curvature_per_m)<1.5f;
        if(focus_visible){
            float shoulder=(focus_final && right_boundary?8.0f:0.0f)*focus_window;
            error=sign*((normalized_left+normalized_right)-100.0f-shoulder)*0.5f;
        }
        bool curve_small=route_enabled && route_lap_tracking &&
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE &&
            odometry.distance_mm-route_lap_start_mm>=100.0f &&
            fabsf(route_lap_yaw_deg)<260.0f;
        bool curve_large=route_enabled && ((route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE) ||
                  (route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && !route_corner.final_done));
        bool curve_clear=!recovery && recovery_resume_hrt==0U && !route_settling && !route_partial &&
           route_cross.status==EDGE_ACQUIRED && !blue_left && !blue_right &&
           !blue_assist_active && !blue_junction_override && !boundary_lost &&
           !transition_uncertain && !both_dark_uncertain && !opposite &&
           (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>25.0f &&
           fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<3.5f;
        if(center_evidence && !boundary_lost && !transition_uncertain){
            float center_error=.5f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;
            error=(1.0f-center_mix)*error+center_mix*center_error;
            last_reliable_error=error;
        }
        if(width_seen && !boundary_lost && !transition_uncertain && !both_dark_uncertain){
            float width_error=.5f*(normalized_left-normalized_right)*LINE_STEERING_POLARITY;
            /* Preserve the selected edge; accept a finite optical corridor.
             Opposite sensor observations retain full correction. */
            float mix=route_seq.state==ROUTE_SEQ_DONE?width_window:0.0f;
            error=(1-mix)*error+mix*width_error;
            if(matched && !opposite){
                float tolerance=route_seq.state==ROUTE_SEQ_DONE?0.f:4.f*width_window;
                error=copysignf(fmaxf(0.f,fabsf(error)-tolerance),error);
            }
            last_reliable_error=error;
        }
        /* Start only after confirmed event 2 or 7. Fuse observed direction
         * with a provisional radius and bounded local travel. No FF while the
         * line is ambiguous, during a crossing, or approaching the next marker. */
        float ff_rel=odometry.distance_mm-ff_anchor_mm;
        bool ff_arc=(ff_anchor_event==2U && route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE) ||
            (ff_anchor_event==7U && route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 && !route_corner.final_done);
        float ff_window=ff_arc?fminf(clamp_float((ff_rel-100.0f)/120.0f,0,1),
                            clamp_float((960.0f-ff_rel)/180.0f,0,1)):0;
        float ff_sign=right_boundary?-1.0f:1.0f;
        bool ff_ok=ff_window>0 && curve_clear && !opposite && !boundary_lost &&
            ff_sign*route_heading.rate_dps< -4.0f &&
            fabsf(route_heading.rate_dps)<48.0f && fabsf(error)<26.0f &&
            fabsf(derivative_filtered)<330.0f;
        int straight_zone=0;
        float straight_rel=0,straight_window=0;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && !route_corner.turning){
            if((2&1) && route_corner.initial_count==0U && odometry.distance_mm>250.0f){
                straight_zone=1; straight_rel=odometry.distance_mm;
                straight_window=clamp_float((1500.0f-straight_rel)/250.0f,0,1);
            }else if((2&2) && route_corner.initial_count==1U && first_corner_mm>0){
                straight_zone=2;straight_rel=odometry.distance_mm-first_corner_mm;
                if(straight_rel>140.0f)straight_window=clamp_float((1000.0f-straight_rel)/260.0f,0,1);
            }
        }
        bool straight_valid=straight_window>0 && matched && !recovery && !opposite &&
            recovery_resume_hrt==0 && !route_settling && !route_partial &&
            !blue_left && !blue_right && !blue_junction_override && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && route_cross.status!=EDGE_CROSSING &&
            (active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right)>65.0f &&
            fabsf(error)<12.0f && fabsf(route_heading.rate_dps)<7.0f &&
            fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.5f &&
            fabsf(odometry.curvature_per_m)<1.0f;
        if(!straight_valid || straight_zone!=straight_prev_zone)straight_ticks=0;
        straight_prev_zone=straight_zone;
        if(straight_valid){
            if(straight_ticks==0) straight_yaw=route_heading.yaw_deg;
            if(straight_ticks<25U){
                straight_yaw+=remainderf(route_heading.yaw_deg-straight_yaw,360.0f)/(straight_ticks+1U);
                ++straight_ticks;
            }else {
                straight_yaw-=clamp_float(error*.4f,-2.0f,2.0f)*dt;
                if(fabsf(remainderf(route_heading.yaw_deg-straight_yaw,360.0f))>5.0f)straight_ticks=0;
            }
        }
        const motion_state_t motion_state = classify_motion(odometry.encoder_yaw_rate_deg_s);
        if (fabsf(error) < LINE_CENTER_DEADBAND) error = 0.0f;
        if (!pid_initialized) {
            last_error = error;
            derivative_filtered = 0.0f;
            integral = 0.0f;
            pid_initialized = true;
        }

        const float derivative_raw = (error - last_error) / dt;
        float deriv_tau=width_window>.35f && route_seq.state!=ROUTE_SEQ_DONE && !route_corner.turning && !recovery?.065f:DERIVATIVE_FILTER_TAU_S;
        const float filter_alpha = dt/(deriv_tau+dt);

        derivative_filtered +=
            filter_alpha * (derivative_raw - derivative_filtered);

        const float abs_error = fabsf(error);
        /* 曲線ではエンコーダ由来の旋回角速度も使って減速する。
         * 以前は第2引数を0固定しており、旋回中も直線速度のままになっていた。 */
        int32_t base_speed = calculate_base_speed(
            abs_error, fabsf(odometry.curvature_per_m));
        /* Preview a corner from the rate of change of line error. Encoder
         * curvature confirms the turn after it begins; line-error derivative
         * can request a modest speed reduction before that confirmation. */
        const float preview_ratio = clamp_float(
            fabsf(derivative_filtered) / LINE_TURN_PREVIEW_FULL,
            0.0f, 1.0f);
        const int32_t preview_reduction = (int32_t)(
            preview_ratio * (float)LINE_TURN_PREVIEW_SLOWDOWN + 0.5f);
        base_speed -= preview_reduction;
        if (base_speed < BASE_SPEED_TURN) base_speed = BASE_SPEED_TURN;

        /* After reacquisition, smoothly restore speed rather than jumping
         * straight from pivot/backtrack to the normal cruising speed. */
        if (!recovery && recovery_resume_hrt != 0U) {
            const uint32_t resume_us = (uint32_t)(now_hrt - recovery_resume_hrt);
            if (resume_us < RECOVERY_REJOIN_RAMP_US) {
                const float ratio =
                    (float)resume_us / (float)RECOVERY_REJOIN_RAMP_US;
                const int32_t permitted = RECOVERY_REJOIN_SPEED +
                    (int32_t)(ratio * (float)(
                        BASE_SPEED_STRAIGHT - RECOVERY_REJOIN_SPEED));
                if (base_speed > permitted) base_speed = permitted;
            } else {
                recovery_resume_hrt = 0U;
            }
        }

        /* 状態が曖昧な遷移中や、幅の広いライン・交差部では減速する */
        if (blue_junction_override && base_speed > 75) {
            base_speed = 75;
        }
        if ((recovery || both_dark_uncertain) &&
            base_speed > LINE_BOTH_DARK_MAX_SPEED) {
            base_speed = LINE_BOTH_DARK_MAX_SPEED;
        } else if (line_state == LINE_STATE_TRANSITION &&
                   base_speed > LINE_TRANSITION_MAX_SPEED) {
            base_speed = LINE_TRANSITION_MAX_SPEED;
        }
        if (!recovery && !matched &&
            (boundary_lost || transition_uncertain) &&
            base_speed > UNCERTAIN_BASE_SPEED) {
            base_speed = UNCERTAIN_BASE_SPEED;
        }

#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_CROSS_BASE_CAP_DPS > 0
        if (route_enabled && route_cross.status == EDGE_CROSSING &&
            base_speed > ROUTE_CROSS_BASE_CAP_DPS) {
            base_speed = ROUTE_CROSS_BASE_CAP_DPS;
        }
#endif
#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_OVERLAP_ENTRY_ASSIST
        if (route_enabled && overlap_entry.active && base_speed > 65) base_speed = 65;
#endif
#if ROUTE_SEQUENCE_EXPERIMENT && ROUTE_FINAL_DARK_BLUE_ASSIST
        if (route_enabled && exit_blue_window && base_speed > 185) base_speed = 185;
#endif
        if(curve_small && curve_clear && matched && abs_error<18.0f &&
             fabsf(derivative_filtered)<200.0f)
            base_speed=base_speed>135?base_speed:135;
        if(center_evidence && center_mix>.45f && !boundary_lost && !both_dark_uncertain &&
              fabsf(derivative_filtered)<450.0f && abs_error<35.0f){
            float target=215.0f*clamp_float((45.0f-abs_error)/15.0f,.65f,1.0f);
            base_speed=(int32_t)fmaxf(base_speed,100.0f+(target-100.0f)*center_mix);
        }
        if(ff_ok && fabsf(error)<19.0f && fabsf(derivative_filtered)<225.0f)
            base_speed=(int32_t)fmaxf(base_speed,100.0f+(195.0f-100.0f)*ff_window);
        int32_t local_wheel_max=((center_evidence && center_mix>.45f && !boundary_lost && !both_dark_uncertain && !transition_uncertain && !recovery && recovery_resume_hrt==0 && fabsf(derivative_filtered)<350.0f && abs_error<28.0f) || (ff_ok && fabsf(error)<19.0f && fabsf(derivative_filtered)<225.0f))?285:MAX_WHEEL_SPEED;
        float steering_limit = MAX_STEERING;
        const float limit_from_min =
            (float)base_speed - (float)MIN_WHEEL_SPEED;
        const float limit_from_max =
            (float)local_wheel_max - (float)base_speed;

        if (steering_limit > limit_from_min) {
            steering_limit = limit_from_min;
        }
        if (steering_limit > limit_from_max) {
            steering_limit = limit_from_max;
        }
        if (steering_limit < 0.0f) {
            steering_limit = 0.0f;
        }

        /* Segment identity from completed corner/marker and local encoder
           travel. Instantaneous optical error never selects a different gain.
           Difficult section wins on an active crossing; recovery stays as-is. */
        int gain_wanted=2;
        if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){
            float len0=odometry.distance_mm;
            float len1=odometry.distance_mm-first_corner_mm;
            if(!route_corner.turning && ((route_corner.initial_count==0U && len0<1630) ||
                (route_corner.initial_count==1U && first_corner_mm>0 && len1>=130 && len1<820)))gain_wanted=0;
        }else if(route_lap_tracking && route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE)gain_wanted=3;
        else if(route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE || route_seq.state==ROUTE_SEQ_WAIT_FINAL_90)gain_wanted=1;
        else if(route_seq.state==ROUTE_SEQ_DONE && !route_settling && route_cross.status==EDGE_ACQUIRED &&
                feature_anchor.final_seen && odometry.distance_mm-feature_anchor.last_blue_mm<790)gain_wanted=0;
        if(route_cross.status==EDGE_CROSSING || route_settling || route_partial || route_corner.turning)gain_wanted=2;
        if(!route_enabled)gain_wanted=0;
        if(gain_wanted!=gain_pending){gain_pending=gain_wanted;gain_time=0;}
        else gain_time+=dt;
        /* Fast entry into a difficult stage; no chattering on noisy line data. */
        if(gain_mode!=gain_pending && gain_time>=(gain_pending==2?.08f:.25f)){
            gain_mode=gain_pending;
            syslog(LOG_NOTICE,"GAIN_V10 mode=%d mm=%ld state=%u",gain_mode,(long)odometry.distance_mm,(unsigned)route_seq.state);
        }
        static const float gain_table[4][3]={
                {0.850f,0.055f,0.055f},
                {1.500f,0.080f,0.100f},
                {1.600f,0.080f,0.100f},
                {1.500f,0.070f,0.090f}
        };
        float blend=dt/(.24f+dt),previous_ki=gain_ki;
        gain_kp+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?1.f:gain_table[gain_mode][0])-gain_kp);
        gain_ki+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?.075f:gain_table[gain_mode][1])-gain_ki);
        gain_kd+=blend*((gain_mode==0&&route_seq.state==ROUTE_SEQ_DONE?.080f:gain_table[gain_mode][2])-gain_kd);
        /* Bumpless I term and matching active antiwindup/logging. */
        integral=clamp_float(integral*previous_ki/fmaxf(.01f,gain_ki),-I_TERM_LIMIT/gain_ki,I_TERM_LIMIT/gain_ki);
        const float integral_candidate=clamp_float(integral+(error+last_error)*.5f*dt,-I_TERM_LIMIT/gain_ki,I_TERM_LIMIT/gain_ki);
        const float p_term=gain_kp*error;
        const float d_term=gain_kd*derivative_filtered;
        const float candidate_output=p_term+gain_ki*integral_candidate+d_term;

        const bool pushes_high =
            candidate_output > steering_limit && error > 0.0f;
        const bool pushes_low =
            candidate_output < -steering_limit && error < 0.0f;

        /* 左右両方のセンサーが黒を検出している間は積分しない。
         * この状態では、左右位置の差を信頼できる形で取得できないため。 */
        if (!recovery && matched &&
            !pushes_high && !pushes_low) {
            integral = integral_candidate;
        }

        float steering;
        if (recovery) {
            /* The recovery motor commands below bypass the normal positive
             * speed clamp, allowing a brake, pivot and short reverse. */
            uint32_t lost_us = now_hrt - recovery_start;
            float lost_mm = fabsf(odometry.distance_mm - recovery_distance);
            if (lost_us >= RECOVERY_MAX_US || lost_mm >= RECOVERY_MAX_MM) {
                pup_motor_brake(motor_left);
                pup_motor_brake(motor_right);
                latest_run_end_reason = RUN_END_LINE_LOST;
                latest_run_end_hrt = now_hrt;
                latest_run_error_elapsed_ms = (now_hrt - run_start_hrt) / 1000U;
                latest_run_error_left = (int32_t)(lost_us / 1000U);
                latest_run_error_right = (int32_t)lost_mm;
                hub_display_char('X');
                syslog(LOG_WARNING,
                       "BOUNDARY recovery limit; motors stopped; return to menu; lost_ms=%lu lost_mmx10=%ld LS=%s NORMx10=%ld,%ld",
                       (unsigned long)(lost_us / 1000U),
                       (long)(lost_mm * 10.0f),
                       line_state_name(line_state),
                       (long)(normalized_left * 10.0f),
                       (long)(normalized_right * 10.0f));
                break;
            }
            steering = 0.0f;
        } else {
            const float pid_steering = p_term + gain_ki * integral + d_term;
            if (blue_branch_heading_hold) {
                /* Keep sensor feedback active, but give the route-exit
                 * heading command priority at the merged-line junction. */
                steering =
                    (1.0f - BLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND) *
                        pid_steering +
                    BLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND *
                        blue_branch_steering;
            } else {
                steering = pid_steering + blue_branch_steering;
#if ROUTE_SEQUENCE_EXPERIMENT
                if (route_enabled && route_cross.status == EDGE_CROSSING) steering = ROUTE_CROSS_PID_BLEND * pid_steering + route_bias;
                else if (route_enabled && route_partial) steering = pid_steering + route_bias;
                else if (route_enabled) steering += route_t2_branch_bias;
#endif
            }
        }

        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
              route_corner.initial_count==1U && !route_corner.turning && first_corner_mm>0 &&
              odometry.distance_mm-first_corner_mm>=100.0f &&
              odometry.distance_mm-first_corner_mm<=1150.0f &&
              matched && !recovery && !blue_left && !blue_right && !route_settling &&
              route_cross.status!=EDGE_CROSSING && !boundary_lost && !transition_uncertain &&
              fabsf(odometry.curvature_per_m)<1.5f){
            steering+=clamp_float(.7f*route_heading.rate_dps,-15.0f,15.0f);
        }
        if(focus_visible){
            steering+=clamp_float((focus_final && !right_boundary && !middle_odo_uncertain && !segment_launch_uncertain?1.0f:2.2f)*route_heading.rate_dps,-22.0f,22.0f);
        }
        if(curve_small && curve_clear && fabsf(error)<26.0f &&
                fabsf(derivative_filtered)<400.0f){
            float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/260.0f;
            steering=.90f*steering+.45f*ff;
        }
        if(!(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain)){center_trim=1;center_fit_ticks=0;}
        if(center_evidence && !boundary_lost && !transition_uncertain && !both_dark_uncertain){
            float ff=(right_boundary?1.0f:-1.0f)*(float)base_speed*72.0f/240.0f;
            if(center_mix>.7f && route_heading.gyro_used && abs_error<16.0f && fabsf(derivative_filtered)<220.0f &&
                fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.8f &&
                odometry.linear_speed_mm_s>55.0f){
                float cur=fabsf(route_heading.rate_dps)*.01745329252f*240.0f/fmaxf(odometry.linear_speed_mm_s,1);
                center_trim+=dt/(.4f+dt)*(clamp_float(cur,.85f,1.15f)-center_trim);
                if(center_fit_ticks<18U)++center_fit_ticks;
            }else {center_trim=1.0f;center_fit_ticks=0;}
            if(center_fit_ticks>=18U)ff*=1.0f+.45f*(center_trim-1.0f);
            float center_steer=ff+1.2f*error+.04f*derivative_filtered;
            steering=(1.0f-center_mix)*steering+center_mix*center_steer;
        }
        bool ff_fit_ok=ff_ok && route_heading.gyro_used && abs_error<15.0f && fabsf(derivative_filtered)<180.0f &&
             fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.8f &&
             odometry.linear_speed_mm_s>55.0f;
        float ff_nominal_radius=ff_anchor_event==2U?520.0f:620.0f;
        if(ff_fit_ok){
            float measured_ratio=fabsf(route_heading.rate_dps)*.01745329252f*
                   ff_nominal_radius/fmaxf(odometry.linear_speed_mm_s,1.0f);
            ff_trim+=dt/(.40f+dt)*(clamp_float(measured_ratio,0.80f,1.20f)-ff_trim);
            if(ff_fit_ticks<18U)++ff_fit_ticks;
        }else{
            /* Loss of agreement or optical confidence discards the old fit.
             * No growing absolute heading/position integral enters this trim. */
            ff_trim=1.0f; ff_fit_ticks=0;
        }
        if(ff_ok){
            float correction=ff_fit_ticks>=18U?1.0f+0.70f*(ff_trim-1.0f):1.0f;
            float ff=ff_sign*base_speed*72.0f/ff_nominal_radius*correction;
            steering=(1.0f-ff_window*(1.0f-0.85f))*steering+
                ff_window*0.55f*ff;
        }
        if(straight_valid && straight_ticks>=25U)
            steering+=straight_window*clamp_float(3.0f*remainderf(route_heading.yaw_deg-straight_yaw,360.0f)+
                 1.0f*route_heading.rate_dps,-22.0f,22.0f);
        /* Avoid abrupt reversals at a shallow merge or on reacquisition. */
        const float max_step = STEERING_SLEW_DPS2 * dt;
        steering = clamp_float(steering, previous_steering - max_step,
                               previous_steering + max_step);
        steering = clamp_float(steering, -steering_limit, steering_limit);
        previous_steering = recovery ? 0.0f : steering;

        int32_t left_speed =
            (int32_t)((float)base_speed + steering + 0.5f);
        int32_t right_speed =
            (int32_t)((float)base_speed - steering + 0.5f);

        left_speed = clamp_int32(left_speed,MIN_WHEEL_SPEED,local_wheel_max);
        right_speed = clamp_int32(right_speed,MIN_WHEEL_SPEED,local_wheel_max);
#if ROUTE_SEQUENCE_EXPERIMENT
        /* Add common-mode speed only in long, well-observed straight portions.
         * No position map enters PID; an odometry window ends conservatively
         * before a corner/goal. Steering, recovery and crossing caps remain intact. */
        float boost_window = 0.0f;
        if (route_enabled && route_seq.state == ROUTE_SEQ_WAIT_SECOND_90) {
            if (route_corner.initial_count == 0U && odometry.distance_mm >= 180.0f)
                boost_window = (right_boundary ? LR_FIRST_BOOST : 0.0f) * clamp_float((1600.0f-odometry.distance_mm)/300.0f,0.0f,1.0f);
            else if (route_corner.initial_count == 1U && first_corner_mm > 0.0f &&
                     odometry.distance_mm-first_corner_mm >= 180.0f)
                boost_window = LR_BOTTOM_BOOST * clamp_float((900.0f-(odometry.distance_mm-first_corner_mm))/280.0f,0.0f,1.0f);
        } else if (route_enabled && route_seq.state == ROUTE_SEQ_DONE &&
                   final_corner_mm > 0.0f && odometry.distance_mm-final_corner_mm >= 480.0f &&
                   route_cross.status == EDGE_ACQUIRED && !route_settling) {
            boost_window = LR_FINAL_BOOST * clamp_float((1040.0f-(odometry.distance_mm-final_corner_mm))/260.0f,0.0f,1.0f);
        }
        if (route_enabled && route_seq.state == ROUTE_SEQ_DONE &&
            route_cross.status == EDGE_ACQUIRED && !route_settling) {
            if (blue_left || blue_right) {
                lr_final_blue_seen = true;
                lr_last_blue_mm = odometry.distance_mm;
            }
            const float after_blue = odometry.distance_mm-lr_last_blue_mm;
            if (lr_final_blue_seen && after_blue >= 140.0f && after_blue <= 740.0f)
                boost_window = fmaxf(boost_window,LR_FINAL_BLUE_BOOST *
                    clamp_float((740.0f-after_blue)/220.0f,0.0f,1.0f));
        }
        const bool boost_visible = boost_window > 0.0f && matched && !recovery &&
            recovery_resume_hrt == 0U && !blue_left && !blue_right &&
            !blue_junction_override && !transition_uncertain && !boundary_lost &&
            route_cross.status != EDGE_CROSSING && !route_settling && !route_partial &&
            base_speed >= 150 && abs_error < LR_BOOST_ERROR_LIMIT &&
            fabsf(derivative_filtered) < 300.0f &&
            fabsf(odometry.curvature_per_m) < LR_BOOST_CURVE_LIMIT &&
            fabsf(odometry.encoder_yaw_rate_deg_s) < LR_BOOST_YAW_LIMIT &&
            fabsf(steering) < 40.0f;
        if (boost_visible) {
            if (lr_boost_ready_ticks < 20U) ++lr_boost_ready_ticks;
        } else lr_boost_ready_ticks = 0U;
        const float boost_demand = lr_boost_ready_ticks >= 20U ?
            boost_window * clamp_float((LR_BOOST_ERROR_LIMIT-abs_error)/LR_BOOST_ERROR_LIMIT,0.0f,1.0f)
                         * clamp_float((LR_BOOST_YAW_LIMIT-fabsf(odometry.encoder_yaw_rate_deg_s))/LR_BOOST_YAW_LIMIT,0.0f,1.0f) : 0.0f;
        lr_straight_boost = fminf(boost_demand,lr_straight_boost+LR_BOOST_RAMP*dt);
        const int32_t added_speed=clamp_int32((int32_t)(lr_straight_boost+0.5f),0,180);
        left_speed += added_speed; right_speed += added_speed;
        /* Additional common speed only within conservative straight windows
         * with verified spatial bounds and existing low-turn conditions.
         * 20 ticks hysteresis; immediately remove boost on lost evidence. */
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
           route_corner.initial_count==0U && odometry.distance_mm<280.0f && recovery)
            segment_launch_uncertain=true;
        if(1 && now_hrt-run_start_hrt<=100000U &&
           (active_right_boundary?normalized_right-normalized_left:
               normalized_left-normalized_right)<(right_boundary?50.0f:80.0f))
            segment_launch_uncertain=true;
        if(segment_launch_uncertain){
        bool dist_window=false;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){
            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f &&
               odometry.distance_mm<=1350.0f) dist_window=true;
            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>=280.0f &&
               odometry.distance_mm-first_corner_mm<=650.0f) dist_window=true;
        }
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>=500.0f &&
           odometry.distance_mm-final_corner_mm<=800.0f) dist_window=true;
        bool dist_speed_ok=dist_gate && spatial.near_edge && matched && dist_window &&
            !recovery && recovery_resume_hrt==0U && base_speed>=150 &&
            abs_error<12.0f && fabsf(steering)<30.0f &&
            fabsf(derivative_filtered)<200.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<10.0f;
        if(dist_speed_ok){if(dist_near_ticks<20U)++dist_near_ticks;}
        else dist_near_ticks=0U;
        if(dist_near_ticks>=20U && 40.0f>0.0f)
          dist_extra=fminf(40.0f,dist_extra+100.0f*dt);
        else dist_extra=0.0f;
        int32_t spatial_add=(int32_t)(dist_extra+0.5f);
        /* Preserve the pre-existing route boost envelope (225+180 dps). */
        int32_t headroom=MAX_WHEEL_SPEED+180-(left_speed>right_speed?left_speed:right_speed);
        spatial_add=clamp_int32(spatial_add,0,headroom>0?headroom:0);
        if(spatial_add>0)++dist_boost;
        left_speed+=spatial_add;right_speed+=spatial_add;
        }else{
        /* Supplementary common-mode speed schedule. Reanchor distances to
         * observed corners/blue landmarks. Taper to zero well before the
         * next turn, including margin for accumulated distance error.
         * No speed bonus while crossing or relying on dead reckoning alone. */
        float segment_factor=0.0f;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90){
            if(route_corner.initial_count==0U && odometry.distance_mm>=280.0f)
                segment_factor=clamp_float((1900.0f-odometry.distance_mm)/350.0f,0,1);
            if(route_corner.initial_count==1U && first_corner_mm>0.0f &&
               odometry.distance_mm-first_corner_mm>=(right_boundary?180.0f:280.0f))
                segment_factor=clamp_float(((right_boundary?1200.0f:1100.0f)-(odometry.distance_mm-first_corner_mm))/(right_boundary?400.0f:300.0f),0,1);
        }
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && final_corner_mm>0.0f &&
           odometry.distance_mm-final_corner_mm>=(right_boundary?500.0f:350.0f))
            segment_factor=clamp_float(((right_boundary?800.0f:1300.0f)-(odometry.distance_mm-final_corner_mm))/(right_boundary?180.0f:350.0f),0,1);
        if(1 && route_enabled && route_seq.state==ROUTE_SEQ_DONE &&
           lr_final_blue_seen && odometry.distance_mm-lr_last_blue_mm>=150.0f)
            segment_factor=fmaxf(segment_factor,clamp_float((520.0f-(odometry.distance_mm-lr_last_blue_mm))/180.0f,0,1));
        bool dist_speed_ok=dist_gate && spatial.near_edge && matched && segment_factor>0.0f &&
            !recovery && recovery_resume_hrt==0U && base_speed>=150 &&
            abs_error<12.0f && fabsf(steering)<30.0f &&
            fabsf(derivative_filtered)<200.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<10.0f &&
            fabsf(route_heading.rate_dps)<12.0f;
        if(dist_speed_ok){if(dist_near_ticks<40U)++dist_near_ticks;}
        else dist_near_ticks=0U;
        bool middle_boost=right_boundary && route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U;
        bool first_boost=right_boundary && 1 && route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U;
        int32_t straight_ceiling=middle_boost?500:(first_boost?500:405);
        float straight_demand=middle_boost?315.0f:(first_boost?315.0f:220.0f);
        float straight_ramp=middle_boost?280.0f:(first_boost?280.0f:200.0f);
        float segment_demand=dist_near_ticks>=40U?
             straight_demand*segment_factor*clamp_float((12.0f-abs_error)/6.0f,0,1):0.0f;
        dist_extra=fminf(segment_demand,dist_extra+straight_ramp*dt);
        int32_t spatial_add=(int32_t)(dist_extra+0.5f);
        int32_t headroom=straight_ceiling-(left_speed>right_speed?left_speed:right_speed);
        spatial_add=clamp_int32(spatial_add,0,headroom>0?headroom:0);
        if(spatial_add>0)++dist_boost;
        left_speed+=spatial_add;right_speed+=spatial_add;
        }
        /* Additional middle-straight acceleration only on very strong
         * direct line and low-curvature evidence. Preserve the previous
         * speed outside this local window and after any uncertainty. */
        float mid_rel=odometry.distance_mm-first_corner_mm;
        bool mid_ok=route_enabled && !right_boundary && !segment_launch_uncertain && !middle_odo_uncertain &&
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
            route_corner.initial_count==1U && !route_corner.turning &&
            first_corner_mm>0.0f && mid_rel>=200.0f && mid_rel<1050.0f &&
            dist_gate && spatial.near_edge && matched && !recovery &&
            recovery_resume_hrt==0U && abs_error<8.0f && fabsf(steering)<20.0f &&
            fabsf(derivative_filtered)<150.0f && fabsf(odometry.curvature_per_m)<0.55f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<7.0f &&
            fabsf(route_heading.rate_dps)<9.0f &&
            (active_right_boundary?normalized_right-normalized_left:
                normalized_left-normalized_right)>65.0f;
        if(mid_ok){if(midlocal_ticks<24U)++midlocal_ticks;}else midlocal_ticks=0;
        float mid_conf=fminf(clamp_float((8.0f-abs_error)/4.0f,0,1),
                             clamp_float((7.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/4.0f,0,1));
        float mid_taper=clamp_float((1050.0f-mid_rel)/350.0f,0,1);
        float mid_max=(float)(left_speed>right_speed?left_speed:right_speed);
        float mid_demand=midlocal_ticks>=24U?fmaxf(0,460.0f-mid_max)*mid_conf*mid_taper:0;
        midlocal_add=fminf(mid_demand,midlocal_add+250.0f*dt);
        int32_t mid_extra=(int32_t)(midlocal_add+0.5f);
        left_speed+=mid_extra;right_speed+=mid_extra;
        /* Distinct final straight after the final blue marking.
         * Landmark-relative range, taper before red, and direct optical
         * evidence; no need to trust the integrated global pose.
         * Add only common-mode speed that fits the requested ceiling.
         * This does not clear launch/arc uncertainty or change goal logic. */
        float post_rel=odometry.distance_mm-lr_last_blue_mm;
        bool post_ok=route_enabled && route_seq.state==ROUTE_SEQ_DONE &&
            route_cross.status==EDGE_ACQUIRED && lr_final_blue_seen &&
            final_corner_mm>0.0f && post_rel>=80.0f && post_rel<950.0f &&
            dist_gate && spatial.near_edge && matched && !recovery &&
            recovery_resume_hrt==0U && !blue_junction_override &&
            base_speed>=135 && abs_error<18.0f && fabsf(steering)<40.0f &&
            fabsf(derivative_filtered)<250.0f &&
            fabsf(odometry.encoder_yaw_rate_deg_s)<13.0f &&
            fabsf(route_heading.rate_dps)<15.0f;
        if(post_ok){if(postblue_ticks<20U)++postblue_ticks;}else postblue_ticks=0;
        float post_conf=fminf(clamp_float((18.0f-abs_error)/10.0f,0,1),
                             clamp_float((13.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/7.0f,0,1));
        float post_limit=segment_launch_uncertain?405.0f:500.0f;
        float post_taper=clamp_float((950.0f-post_rel)/350.0f,0,1);
        float post_max=(float)(left_speed>right_speed?left_speed:right_speed);
        float post_demand=postblue_ticks>=20U?fmaxf(0,post_limit-post_max)*post_conf*post_taper:0;
        postblue_add=fminf(post_demand,postblue_add+450.0f*dt);
        int32_t post_extra=(int32_t)(postblue_add+0.5f);
        left_speed+=post_extra;right_speed+=post_extra;
        /* Local straight-only speed increment, capped before the next
         * corner or marker. Distances are relative to sensed route events. */
        float local_window=0.0f;
        if(route_enabled && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && !route_corner.turning){
            if(route_corner.initial_count==0U && odometry.distance_mm>=240.0f)
                local_window=clamp_float((1680.0f-odometry.distance_mm)/350.0f,0,1);
            else if(route_corner.initial_count==1U && first_corner_mm>0 && mid_rel>=200.0f)
                local_window=clamp_float((1050.0f-mid_rel)/350.0f,0,1);
        }
        if(route_enabled && route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen && post_rel>=80.0f)
            local_window=fmaxf(local_window,clamp_float((760.0f-post_rel)/300.0f,0,1));
        float local_contrast=active_right_boundary?normalized_right-normalized_left:normalized_left-normalized_right;
        bool local_fast_ok=local_window>0 && matched && !recovery && recovery_resume_hrt==0U &&
          !route_settling && !route_partial && !blue_left && !blue_right && !blue_junction_override &&
          !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
          route_cross.status!=EDGE_CROSSING && local_contrast>=68.0f && base_speed>=150 && ((!segment_launch_uncertain && !middle_odo_uncertain) || (focus_visible && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<0.8f)) &&
          abs_error<8.0f && fabsf(derivative_filtered)<115.0f && fabsf(steering)<25.0f &&
          fabsf(odometry.curvature_per_m)<.55f && fabsf(odometry.encoder_yaw_rate_deg_s)<7.0f &&
          fabsf(route_heading.rate_dps)<7.0f && fabsf(route_heading.rate_dps-odometry.encoder_yaw_rate_deg_s)<1.2f && left_speed>0 && right_speed>0;
        if(local_fast_ok){if(local_fast_ticks<40U)++local_fast_ticks;}else local_fast_ticks=0;
        float local_hi=(float)(left_speed>right_speed?left_speed:right_speed);
        float local_cap=(focus_final && focus_visible?610.0f:(focus_visible?570.0f:520.0f));
        float local_conf=clamp_float((10.0f-abs_error)/6.0f,0,1)*
                         clamp_float((7.0f-fabsf(odometry.encoder_yaw_rate_deg_s))/5.0f,0,1);
        float local_want=local_fast_ticks>=(focus_final && focus_visible?26U:40U)?fmaxf(0,local_cap-local_hi)*local_conf*local_window:0;
        local_fast_add=fminf(local_want,local_fast_add+(focus_final && focus_visible?460.0f:220.0f)*dt);
        if(ROUTE_ADAPTIVE_FF_DIAGNOSTICS && (focus_mid || focus_final) && ((now_hrt/10000U)%20U)==0U){
            syslog(LOG_NOTICE,"FOCUS t=%lu M=%d F=%d rel=%ld w=%ld",
             (unsigned long)now_hrt,focus_mid,focus_final,(long)(focus_mid?focus_mid_rel:focus_post_rel),(long)(focus_window*100));
            syslog(LOG_NOTICE,"FOCUS_CTRL visible=%d matched=%d err=%ld yr=%ld add=%ld",
             focus_visible,matched,(long)(error*10),(long)(route_heading.rate_dps*10),(long)local_fast_add);
            syslog(LOG_NOTICE,"FOCUS_SENSE hi=%ld norm=%ld,%ld",
             (long)local_hi,(long)normalized_left,(long)normalized_right);
        }
        /* Multiply both wheel commands rather than reducing curvature. */
        float local_ratio=1.0f+local_fast_add/fmaxf(1.0f,local_hi);
        left_speed=(int32_t)(left_speed*local_ratio+0.5f);
        right_speed=(int32_t)(right_speed*local_ratio+0.5f);
        float straight_hi=(float)fmaxf(left_speed,right_speed);
        float straight_want=straight_valid && straight_ticks>=25U && left_speed>0 && right_speed>0 &&
              fabsf(derivative_filtered)<190.0f && fabsf(steering)<22.0f?
            fmaxf(0,310.0f-straight_hi)*straight_window*clamp_float((12.0f-abs_error)/7.0f,0,1):0;
        straight_add=fminf(straight_want,straight_add+300.0f*dt);
        float straight_mul=1.0f+straight_add/fmaxf(1,straight_hi);
        left_speed=(int32_t)(left_speed*straight_mul+.5f);
        right_speed=(int32_t)(right_speed*straight_mul+.5f);
        /* Secondary curve-local speed increment. On uncertain evidence
         * return immediately to the frozen prior command. Scale both wheels
         * by one ratio, not a common additive increment that flattens turns. */
        bool curve_fast_ok=false && (curve_small || curve_large) && curve_clear &&
            fabsf(odometry.curvature_per_m)<9.0f &&
            fabsf(route_heading.rate_dps)<52.0f && abs_error<32.0f &&
            fabsf(derivative_filtered)<380.0f && left_speed>0 && right_speed>0;
        if(curve_fast_ok){if(curve_fast_ticks<8U)++curve_fast_ticks;}
        else curve_fast_ticks=0;
        float curve_fast_want=curve_fast_ticks>=8U?.60f*
           clamp_float((32.0f-abs_error)/12.0f,0,1):0;
        curve_fast_ratio=fminf(curve_fast_want,curve_fast_ratio+1.8f*dt);
        float curve_fast_hi=(float)(left_speed>right_speed?left_speed:right_speed);
        float curve_fast_mul=fminf(1.0f+curve_fast_ratio,320.0f/fmaxf(curve_fast_hi,1.0f));
        if(curve_fast_mul>1.0f){left_speed=(int32_t)(left_speed*curve_fast_mul+.5f);
                                right_speed=(int32_t)(right_speed*curve_fast_mul+.5f);}
        /* Curvature-preserving speed boost: use observable expected edge
         * contrast (including partial high-contrast samples), not map pose.
         * Scaling both commands maintains commanded wheel-speed ratio.
         * Existing line uncertainty, crossing and recovery caps dominate. */
        const bool more_arc=(right_boundary || !late_t6_uncertain) && ((route_seq.state==ROUTE_SEQ_WAIT_FINAL_90 || (right_boundary && (route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE || route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE))));
        const bool arc_sector=more_arc || route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE ||
            route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
            (0 && route_seq.state==ROUTE_SEQ_WAIT_FINAL_90);
        float speed_contrast=active_right_boundary?normalized_right-normalized_left:
            normalized_left-normalized_right;
        bool arc_speed_ok=false && route_enabled && arc_sector && (0 || !segment_launch_uncertain) && (more_arc || right_boundary) && speed_contrast>=(more_arc?(right_boundary?30.0f:28.0f):35.0f) &&
            route_cross.status==EDGE_ACQUIRED && !route_settling && !route_partial &&
            !recovery && recovery_resume_hrt==0U && !opposite && !boundary_lost &&
            !transition_uncertain && !both_dark_uncertain && !blue_left && !blue_right &&
            !blue_assist_active && !blue_junction_override &&
            fabsf(odometry.curvature_per_m)<8.0f && abs_error<(more_arc?34.0f:28.0f) &&
            fabsf(derivative_filtered)<(more_arc?450.0f:350.0f) && left_speed>0 && right_speed>0;
        if(arc_speed_ok){if(arc_speed_ready<(right_boundary?12U:30U))++arc_speed_ready;}
        else arc_speed_ready=0;
        float want_arc=arc_speed_ready>=(right_boundary?12U:30U)?(more_arc && right_boundary?0.400f:0.300f)*
            clamp_float(((more_arc?34.0f:28.0f)-abs_error)/12.0f,0,1):0;
        arc_speed_ratio=fminf(want_arc,arc_speed_ratio+(right_boundary?1.8f:0.8f)*dt);
        float hi_arc=(float)(left_speed>right_speed?left_speed:right_speed);
        float ratio_arc=fminf(1.0f+arc_speed_ratio,(more_arc?250.0f:(float)MAX_WHEEL_SPEED)/fmaxf(hi_arc,1));
        if(ratio_arc>1.0f){
            left_speed=(int32_t)(left_speed*ratio_arc+0.5f);
            right_speed=(int32_t)(right_speed*ratio_arc+0.5f);
        }
#endif

        bool recovery_braking = false;
        uint8_t recovery_stage = 0U; /* 0 normal, 1 soft, 2 brake,
                                      * 3 initial pivot, 4 reverse, 5 reverse pivot */
        if (recovery) {
            const uint32_t recovery_us = (uint32_t)(now_hrt - recovery_start);
            if (recovery_on_curve) {
                /* Corner recovery: continue forward slowly with a firm arc in
                 * the same direction, rather than stopping and reversing. */
                /* If the stripe has crossed to the opposite sensor, the
                 * confirmed side evidence is stronger than the stale turn
                 * direction captured when recovery began. Reverse the arc
                 * direction captured when recovery began, once the side estimate is trusted. */
                if (side_confidence >= LINE_SIDE_SCAN_CONFIDENCE &&
                    line_side != 0 &&
                    recovery_direction != (float)line_side) {
                    recovery_direction = (float)line_side;
                    syslog(LOG_NOTICE,
                           "BOUNDARY curve scan reversed dir=%ld conf=%ld",
                           (long)recovery_direction, (long)side_confidence);
                }
                recovery_stage = 1U;
                const int32_t turn = RECOVERY_SOFT_SPEED;
                const int32_t correction = recovery_direction > 0.0f ? turn : -turn;
                /* Tight arc: allow the inner wheel to reverse, limiting outward drift. */
                left_speed = RECOVERY_SOFT_SPEED / 2 + correction;
                right_speed = RECOVERY_SOFT_SPEED / 2 - correction;
            } else {
            const float advance_mm =
                fabsf(odometry.distance_mm - recovery_distance);
            /* A mild deviation gets a short low-speed, forward-only turn.
             * Escalate if the turn has gone on too long or travelled too far. */
            /* Re-evaluate the estimator during soft recovery. A newly
             * observed opposite boundary or expiring confidence must stop
             * forward travel rather than continuing in the old direction. */
            if (recovery_soft &&
                (recovery_on_curve || recovery_us >= RECOVERY_SOFT_US ||
                 advance_mm >= RECOVERY_SOFT_MAX_MM ||
                 side_confidence < LINE_SIDE_SCAN_CONFIDENCE ||
                 opposite ||
                 (line_side != 0 &&
                  recovery_direction != (float)line_side &&
                  side_confidence >= LINE_SIDE_SOFT_CONFIDENCE))) {
                recovery_soft = false;
                recovery_hard_start = now_hrt;
                recovery_back_started = false;
                if (side_confidence >= LINE_SIDE_SCAN_CONFIDENCE)
                    recovery_direction = (float)line_side;
                syslog(LOG_NOTICE,
                       "BOUNDARY recovery escalating to pivot; confidence=%ld",
                       (long)side_confidence);
            }

            if (recovery_soft && !recovery_on_curve) {
                recovery_stage = 1U;
                const int32_t correction = recovery_direction > 0.0f
                    ? RECOVERY_SOFT_TURN : -RECOVERY_SOFT_TURN;
                left_speed = RECOVERY_SOFT_SPEED + correction;
                right_speed = RECOVERY_SOFT_SPEED - correction;
            } else {
                /* Positive wheel-speed difference is a right turn.
                 * Search first in the likely direction, then backtrack
                 * and scan the other side. */
                const uint32_t hard_us =
                    (uint32_t)(now_hrt - recovery_hard_start);
                const int32_t pivot_left = recovery_direction > 0.0f
                    ? RECOVERY_PIVOT_DPS : -RECOVERY_PIVOT_DPS;
                if (hard_us < RECOVERY_BRAKE_US) {
                    recovery_stage = 2U;
                    recovery_braking = true;
                    left_speed = 0;
                    right_speed = 0;
                } else if (hard_us < RECOVERY_PIVOT_END_US) {
                    recovery_stage = 3U;
                    left_speed = pivot_left;
                    right_speed = -pivot_left;
                } else if (hard_us < RECOVERY_BACK_END_US) {
                    recovery_stage = 4U;
                    if (!recovery_back_started) {
                        recovery_back_start_mm = odometry.distance_mm;
                        recovery_back_started = true;
                    }
                    const float back_mm = fabsf(
                        odometry.distance_mm - recovery_back_start_mm);
                    if (back_mm < RECOVERY_BACK_MAX_MM) {
                        left_speed = -RECOVERY_BACK_DPS;
                        right_speed = -RECOVERY_BACK_DPS;
                    } else {
                        recovery_braking = true;
                        left_speed = 0;
                        right_speed = 0;
                    }
                } else {
                    recovery_stage = 5U;
                    left_speed = -pivot_left;
                    right_speed = pivot_left;
                }
            }
            }
        }


        /* Only reduce speeds during the observed junction and unverified
           post-switch entry. Preserve differential ratio and recovery. */
        if(true && route_enabled && !recovery && left_speed>0 && right_speed>0 &&
           ((route_seq.state==ROUTE_SEQ_WAIT_T2 && route_seq.t2_blue_seen) ||
             (route_seq.state==ROUTE_SEQ_WAIT_FIRST_BLUE && ff_anchor_event==2U &&
              right_boundary && field_entry_level==0U))){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,155.0f/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
 
        if(route_enabled && route_lap_tracking && !recovery &&
           (route_seq.state==ROUTE_SEQ_WAIT_SECOND_BLUE ||
            route_seq.state==ROUTE_SEQ_SECOND_BLUE_ACTIVE) &&
            left_speed>0 && right_speed>0){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,135.0f/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
        /* Keep all junctions and turns conservative, regardless of optional
           speed requests. Margin is established before crossing begins. */
        if(route_enabled && !recovery && route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 &&
             route_corner.initial_count<2 && left_speed>0 && right_speed>0){
            float d=route_corner.initial_count==0?odometry.distance_mm:odometry.distance_mm-first_corner_mm;
            float approach=route_corner.initial_count==0?1850.f:900.f;
            float ratio=clamp_float((d-approach)/220.f,0,1);
            float cap=185.f-30.f*ratio;
            if(route_corner.turning && fabsf(route_heading.rate_dps)>6.f)cap=fminf(cap,155.f);
            float hi=fmaxf(left_speed,right_speed);
            if(hi>cap){left_speed=(int32_t)(left_speed*cap/hi+.5f);right_speed=(int32_t)(right_speed*cap/hi+.5f);}
        }
        if(route_enabled && !recovery && left_speed>0 && right_speed>0 &&
           (route_cross.status==EDGE_CROSSING || route_settling ||
            (ff_anchor_event>=2U && ff_anchor_event<=7U) ||
            route_corner.turning || blue_left || blue_right)){
            float cap=(route_cross.status==EDGE_CROSSING || blue_left || blue_right)?
                110.0f:185.0f;
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,cap/fmaxf(1.0f,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
        if(route_seq.state==ROUTE_SEQ_DONE && lr_final_blue_seen && width_rel>760 &&
            left_speed>0 && right_speed>0 && !recovery){
            float hi=fmaxf(left_speed,right_speed);
            float ratio=fminf(1.0f,110.0f/fmaxf(1,hi));
            left_speed=(int32_t)(left_speed*ratio+.5f);
            right_speed=(int32_t)(right_speed*ratio+.5f);
        }
        /* Hold common-mode cruise, preserve differential steering. Bad
           line evidence and junction/recovery caps ALWAYS take priority. */
        int cz=0;float cr=0;
        if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==0U){
            cz=1;cr=odometry.distance_mm;
            if(cr<260 || cr>1450)cz=0;
        }else if(route_seq.state==ROUTE_SEQ_WAIT_SECOND_90 && route_corner.initial_count==1U && first_corner_mm>0){
            cz=2;cr=odometry.distance_mm-first_corner_mm;
            if(cr<240 || cr>730)cz=0;
        }else if(route_seq.state==ROUTE_SEQ_DONE && feature_anchor.final_seen){
            cz=3;cr=odometry.distance_mm-feature_anchor.last_blue_mm;
            if(cr<150 || cr>600)cz=0;
        }
        bool hard=route_enabled && cz && !recovery && recovery_resume_hrt==0 &&
            !route_settling && !route_partial && !route_corner.turning &&
            route_cross.status!=EDGE_CROSSING && !blue_left && !blue_right &&
            !boundary_lost && !transition_uncertain && !both_dark_uncertain &&
            left_speed>0 && right_speed>0 &&
            center_min<79 && normalized_left+normalized_right<171 &&
            fabsf(route_heading.rate_dps)<21 && fabsf(steering)<65;
        bool stable=hard && center_min<71 && fabsf(route_heading.rate_dps)<11 &&
            fabsf(steering)<40 && (width_seen||matched);
        if(cz!=cruise_zone || !hard){
            cruise_good=cruise_bad=0;cruise_active=false;cruise_zone=cz;
        }
        if(stable){cruise_good+=dt;cruise_bad=0;}
        else if(hard){cruise_bad+=dt;if(cruise_bad>.20f){cruise_good=0;cruise_active=false;}}
        if(cruise_good>=.40f && hard)cruise_active=true;
        if(left_speed>0 && right_speed>0 && !recovery){
            float mean=.5f*(left_speed+right_speed),hi=fmaxf(left_speed,right_speed);
            float target=mean;
            if(cruise_active && hard){
                float edge_cap=cz==1?1450.f:cz==2?730.f:600.f;
                float ramp=clamp_float((edge_cap-cr)/170,0,1);
                /* Maintain a consistent command mean across small steering corrections. */
                target=fminf(165.f+(245.0f-165.f)*ramp, fminf(245.0f,285.f*mean/fmaxf(1,hi)));
            }
            if(cruise_active && hard){
                if(cruise_cmd<=0)cruise_cmd=mean;
                cruise_cmd+=clamp_float(target-cruise_cmd,-200.f*dt,135.f*dt);
                if(cz==3){
                    float ratio=cruise_cmd/fmaxf(1,mean);
                    ratio=fminf(ratio,285.f/fmaxf(1,hi));
                    left_speed=(int32_t)(left_speed*ratio+.5f);
                    right_speed=(int32_t)(right_speed*ratio+.5f);
                    smooth_valid=false;
                }else{
                float diff=clamp_float(.5f*(left_speed-right_speed),-55.f,55.f);
                if(!smooth_valid){smooth_diff=diff;smooth_valid=true;}
                float dest=smooth_diff+dt/(.065f+dt)*(diff-smooth_diff);
                smooth_diff+=clamp_float(dest-smooth_diff,-380.f*dt,380.f*dt);
                float common=fminf(cruise_cmd,285.f-fabsf(smooth_diff));
                left_speed=(int32_t)(common+smooth_diff+.5f);
                right_speed=(int32_t)(common-smooth_diff+.5f);}
            }else{
                /* No delayed slowing outside a verified corridor. Upward
                   changes elsewhere are bounded without overriding lower caps. */
                if(cruise_cmd>0 && mean>cruise_cmd+135.f*dt && hard){
                    float ratio=(cruise_cmd+135.f*dt)/fmaxf(1,mean);
                    left_speed=(int32_t)(left_speed*ratio+.5f);
                    right_speed=(int32_t)(right_speed*ratio+.5f);
                }
                cruise_cmd=.5f*(left_speed+right_speed);smooth_valid=false;
            }
        }else{cruise_cmd=0;cruise_active=false;cruise_good=0;smooth_valid=false;}
        const pbio_error_t left_result = recovery_braking
            ? pup_motor_brake(motor_left)
            : pup_motor_set_speed(motor_left, left_speed);
        const pbio_error_t right_result = recovery_braking
            ? pup_motor_brake(motor_right)
            : pup_motor_set_speed(motor_right, right_speed);

        if (left_result != PBIO_SUCCESS ||
            right_result != PBIO_SUCCESS) {
            pup_motor_brake(motor_left);
            pup_motor_brake(motor_right);
            running = false;
            run_finished = true;
            latest_run_end_reason = RUN_END_MOTOR_ERROR;
            latest_run_error_code = RUN_ERROR_MOTOR_COMMAND;
            latest_run_error_elapsed_ms =
                (uint32_t)(now_hrt - run_start_hrt) / 1000U;
            latest_run_error_left = (int32_t)left_result;
            latest_run_error_right = (int32_t)right_result;
            latest_run_end_hrt = now_hrt;
            pid_initialized = false;
            integral = 0.0f;
            derivative_filtered = 0.0f;

            odometry.initialized = false;

            syslog(LOG_ERROR,
                   "PID V2: motor command failed L=%d R=%d",
                   (int)left_result, (int)right_result);
        }

        /* 10Hz RAM sampling; 1Hz live diagnostics. */
        if (++run_log_ticks >= RUN_LOG_INTERVAL_TICKS || run_log_count == 0) {
            run_log_ticks = 0;
            float imu_accel[3] = {0.0f, 0.0f, 0.0f};
            float imu_gyro_latest[3] = {0.0f, 0.0f, 0.0f};
            float imu_yaw_deg = 0.0f;
            float imu_z_bias_dps = 0.0f;
            uint32_t imu_samples = 0U;
            uint32_t imu_tick_overruns = 0U;
            uint16_t imu_dt_us = 0U;
            uint16_t imu_max_dt_us = 0U;
            bool imu_bias_valid = false;
            if (imu_available) {
                hub_imu_get_acceleration(imu_accel);
                if (loc_cpu() == E_OK) {
                    for (int axis = 0; axis < 3; ++axis) {
                        imu_gyro_latest[axis] = imu_estimator.gyro[axis];
                    }
                    imu_yaw_deg = imu_estimator.yaw_deg;
                    imu_z_bias_dps = imu_estimator.z_bias_dps;
                    imu_bias_valid = imu_estimator.bias_valid;
                    imu_samples = imu_estimator.samples;
                    imu_dt_us = imu_estimator.dt_us;
                    imu_max_dt_us = imu_estimator.max_dt_us;
                    imu_tick_overruns = imu_estimator.overruns;
                    unl_cpu();
                }
            }
            /* Same slot as append_run_log below. Store only in RAM while driving.
             * Connect USB and export after stopping (D menu). Power loss clears RAM. */
            run_log_record_t *diag = &run_log[run_log_write_index];
            diag->battery_mv = hub_battery_get_voltage();
            diag->battery_ma = hub_battery_get_current();
            diag->route_state = (uint8_t)route_seq.state;
            diag->corner_count = route_corner.initial_count;
            diag->gain_mode = (uint8_t)gain_mode;
            diag->corner_turning = route_corner.turning ? 1U : 0U;
            append_run_log(
                now_hrt,
                run_start_hrt,
                &sample_left.rgb,
                &sample_right.rgb,
                normalized_left,
                normalized_right,
                error,
                steering,
                left_speed,
                right_speed,
                &odometry,
                line_state,
                motion_state, p_term, gain_ki * integral, d_term, actual_dt_us, recovery,
                imu_gyro_latest, imu_accel, imu_available,
                imu_yaw_deg, imu_z_bias_dps, imu_bias_valid,
                imu_samples, imu_dt_us, imu_max_dt_us, imu_tick_overruns,
                recovery_stage, line_side, side_confidence
            );
        }
        if (++diagnostic_log_ticks >= DIAGNOSTIC_LOG_INTERVAL_TICKS) {
            diagnostic_log_ticks = 0;
            syslog(LOG_NOTICE,
                   "TRACE t=%ld LS=%s MS=%s RAW=%ld,%ld",
                   (long)(now_hrt / 1000U),
                   line_state_name(line_state),
                   motion_state_name(motion_state),
                   (long)reflection_left,
                   (long)reflection_right);
            syslog(LOG_NOTICE,
                   "TRACE SENSE NORMx10=%ld,%ld ERRx10=%ld STEERx10=%ld",
                   (long)(normalized_left * 10.0f),
                   (long)(normalized_right * 10.0f),
                   (long)(error * 10.0f),
                   (long)(steering * 10.0f));

            syslog(LOG_NOTICE,
                   "ODOM ENC_Hx10=%ld X=%ld Y=%ld D=%ld V=%ld",
                   (long)(odometry.heading_rad * ODOM_RAD_TO_DEG * 10.0f),
                   (long)odometry.x_mm,
                   (long)odometry.y_mm,
                   (long)odometry.distance_mm,
                   (long)odometry.linear_speed_mm_s);
            syslog(LOG_NOTICE, "PID Px10=%ld Ix10=%ld Dx10=%ld REC=%d",
                   (long)(p_term * 10.0f), (long)(gain_ki * integral * 10.0f),
                   (long)(d_term * 10.0f), recovery ? 1 : 0);
            syslog(LOG_NOTICE, "WHEEL ACT L=%ld R=%ld DT_US=%lu",
                   (long)odometry.measured_left_dps, (long)odometry.measured_right_dps,
                   (unsigned long)actual_dt_us);

            syslog(LOG_NOTICE,
                   "MOTOR CMD L=%ld R=%ld",
                   (long)left_speed,
                   (long)right_speed);
        }

        last_error = error;
    }

    stop_control_clock();
    pup_motor_brake(motor_left);
    pup_motor_brake(motor_right);
    if (cross_tone.active) { hub_speaker_stop(); cross_tone.active = false; }
    if (imu_available && loc_cpu() == E_OK) {
        imu_estimator.running = false;
        imu_estimator.stationary = false;
        unl_cpu();
    }
    syslog(LOG_NOTICE,"TEMP observer tracking=%u valid=%u borrowed=%u restart=%u gyro=%u",
        temporal_tracking,temporal_valid,temporal_borrowed,temporal_restart,temporal_gyro);
    syslog(LOG_NOTICE,"TEMP heading=%u",temporal_heading);
    syslog(LOG_NOTICE,"DIST observer eligible=%u valid=%u near=%u applied=%u boost=%u",
      dist_eligible,dist_valid,dist_near,dist_applied,dist_boost);
    hub_display_char('M');
    syslog(LOG_NOTICE,
           "PID V2: run finished; return to menu; samples=%lu overwritten=%lu",
           (unsigned long)run_log_count,
           (unsigned long)run_log_overwritten);
    wait_hub_buttons_released();
    }
}
