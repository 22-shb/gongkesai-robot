#ifndef CHASSIS_TASK1_H
#define CHASSIS_TASK1_H
#include "map_path.h"

#define TASK1_FORWARD_MM (660.0f)
#define TASK1_WAIT_MS (5000U)
#define TASK1_CONTINUE_MM (1730.0f)
#define TASK1_PA1_PULSE_MS (1000U)
#define TASK1_CONTINUE_WAIT_MS (1000U)
#define TASK1_EXTRA_FORWARD_MM (550.0f)
#define TASK1_FINAL_LEFT_MM (30.0f)
#define TASK1_FINAL_FORWARD_MM (930.0f)
#define TASK1_FINAL_WAIT_MS (1000U)
#define TASK1_LAST_FORWARD_MM (1610.0f)
#if defined(CHASSIS_ROUTE_R41) && CHASSIS_ROUTE_R41
#define TASK1_SPEED_RPM (120U)
#else
#define TASK1_SPEED_RPM (110U)
#endif
#define TASK1_ROUTE_PREFIX_COUNT (9U)
#define TASK1_POST_TURN_LEFT_MM (50.0f)
#define TASK1_POST_TURN_LEFT_RPM (110U)
/* Task1/vision project targets enable this; historical standalone tests may
 * retain the original route by leaving it at zero. */
#ifndef TASK1_SKIP_POST_TURN_LEFT
#define TASK1_SKIP_POST_TURN_LEFT (0)
#endif
#if TASK1_SKIP_POST_TURN_LEFT
#define TASK1_POST_TURN_LEFT_STEP_COUNT (0U)
#else
#define TASK1_POST_TURN_LEFT_STEP_COUNT (1U)
#endif
#define TASK1_EXTRA_ZERO_STEP_INDEX (6U) /* Insert after the 845 mm strafe. */
#define TASK1_EXTRA_ZERO_STEP_COUNT (1U)
#define TASK1_TASK_STEP_INDEX (TASK1_ROUTE_PREFIX_COUNT + TASK1_EXTRA_ZERO_STEP_COUNT + TASK1_POST_TURN_LEFT_STEP_COUNT)
#define TASK1_CHAIN_PREFIX_STEPS (TASK1_TASK_STEP_INDEX + 1U)
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
#define TASK1_POST_WAIT_STEP_COUNT (0U)
#else
#define TASK1_POST_WAIT_STEP_COUNT (1U)
#endif
#define TASK1_CONTINUE_STEP_INDEX (TASK1_TASK_STEP_INDEX + 1U + TASK1_POST_WAIT_STEP_COUNT)
#define TASK2_ROUTE_STEP_INDEX (TASK1_CONTINUE_STEP_INDEX + 1U)
#define TASK3_ROUTE_STEP_INDEX (TASK1_CONTINUE_STEP_INDEX + 7U) /* Pause after the final left strafe. */
#define TASK1_TEST_STEP_COUNT (TASK1_CONTINUE_STEP_INDEX + 10U)
#if R41_ROUTE_ONLY || R41_BALL_ONLY
#define TASK1_ACTIVE_STEP_COUNT (TASK1_TEST_STEP_COUNT - 3U) /* Omit PA1 and both stopped waits. */
#else
#define TASK1_ACTIVE_STEP_COUNT TASK1_TEST_STEP_COUNT
#endif
#ifndef CHASSIS_TASK1_TEST_MODE
#define CHASSIS_TASK1_TEST_MODE (0)
#endif
#if (CHASSIS_TASK1_TEST_MODE != 0) && (CHASSIS_TASK1_TEST_MODE != 1)
#error "CHASSIS_TASK1_TEST_MODE must be 0 or 1"
#endif

/* Main-loop only. Start once at the task map step; map/motion updates own
 * completion, health, stopping and faults. Map headings are RIGHT-positive. */
MotionResult Task1_Start(float map_heading_deg);
/* Stable storage: early forwards use encoder distance and IMU heading feedback;
 * prefix with an extra zero-heading calibration at step 7,
 * task, waits/straights, PA1 pulse after 1730 mm,
 * right 30 mm, turn to 178.75,
 * left 30 mm, forward 930 mm, stopped wait 1s, then 1610 mm.
 * No original final 2550 mm straight.
 * Build while idle, before MapPath_Start. No implicit motion or yaw reset. */
const MapStep *Task1_GetTestRoute(uint16_t *count);
#endif
