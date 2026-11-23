#ifndef TASK3_CONFIG_H
#define TASK3_CONFIG_H
/* Angles are accumulated motor shaft angles in hundredths of a degree. */
#define TASK3_VIEW_CDEG {26000L,11000L,9000L}
#define TASK3_VIEW_RPM {18U,18U,20U}
#define TASK3_SHAPE 2U /* 1 cylinder, 2 cone, 3 waist drum */
#define TASK3_CHASSIS_X_SIGN 1 /* positive DX -> forward */
#define TASK3_SEARCH_RPM 50
#define TASK3_APPROACH_RPM 22
#define TASK3_APPROACH_BRAKE_PX 12 /* Stop before entering fine X alignment. */
#define TASK3_ALIGN_MAX_RPM 3
#define TASK3_X_RPM_PER_100PX 30L
/* Set the encoder travel cutoff from the left starting point, in millimeters.
 * Leave room for braking. Zero inhibits any chassis movement. */
#ifndef TASK3_SCAN_MAX_MM
#define TASK3_SCAN_MAX_MM 2000U
#endif
/* Match the physical PA0 zero used when recording action 2. */
#ifndef TASK3_GRIP_CHANNEL
#define TASK3_GRIP_CHANNEL 2U /* 0 disabled, 1 TIM1_CH1, 2 TIM2_CH3 */
#define TASK3_GRIP_OPEN_DEG 90U
#define TASK3_GRIP_CLOSE_DEG 0U
#endif
#if TASK3_GRIP_CHANNEL == 0U
#error The integrated route requires a gripper channel before it can resume.
#endif
#define TASK3_GRIP_SETTLE_MS 600U
/* Photo 2 raw M2 -137.11 / M3 +379.85 deg minus action 2's PA0 base
 * of -1317 / +1305 encoder units (65536 units per shaft revolution). */
#define TASK3_RECOVER_M2_CDEG (-12988L)
#define TASK3_RECOVER_M3_CDEG 37268L
#define TASK3_RECOVER_RPM {18U,6U,6U}
#if TASK3_GRIP_CHANNEL > 2U || (TASK3_GRIP_CHANNEL && (TASK3_GRIP_OPEN_DEG == TASK3_GRIP_CLOSE_DEG || TASK3_GRIP_OPEN_DEG > 270U || TASK3_GRIP_CLOSE_DEG > 270U))
#error Set a supported gripper channel and distinct open/close angles
#endif
#define TASK3_HOLD_TOL_UNITS 364LL
#define TASK3_STILL_TOL_UNITS 40LL
#define TASK3_TOL_PX 3
#define TASK3_STABLE_MS 300U
#define TASK3_STABLE_FRAMES 3U
#define TASK3_COMMAND_MS 80U
#define TASK3_FRAME_AGE_MS 150U
#define TASK3_RX_TIMEOUT_MS 500U
#define TASK3_START_WAIT_MS 3000U
#define TASK3_LOST_WAIT_MS 3000U
#define TASK3_NO_TARGET_MS 30000U
#define TASK3_PREP_TIMEOUT_MS 60000U
#define TASK3_TASK_TIMEOUT_MS 120000U
#define TASK3_RX_CAPACITY 512U
#endif
