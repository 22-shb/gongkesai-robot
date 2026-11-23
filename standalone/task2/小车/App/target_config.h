#ifndef TARGET_CONFIG_H
#define TARGET_CONFIG_H
#ifndef TARGET_CAMERA_LINK_TEST
#define TARGET_CAMERA_LINK_TEST 0 /* separate OK test HEX overrides to1 */
#endif
#ifndef TARGET_LASER_CALIBRATION
#define TARGET_LASER_CALIBRATION 0
#endif
#ifndef TARGET_AIM_FEEDBACK_DIAGNOSTICS
#define TARGET_AIM_FEEDBACK_DIAGNOSTICS 0 /* visual stage writes only, no motor polling */
#endif
/* Preparation: EXACT task1 motor-shaft offsets from manually confirmed zero. */
#define TARGET_PREP_CDEG {26000L,-15300L,37800L}
#define TARGET_PREP_RPM {18U,18U,20U}
#define TARGET_M1_SIGN (-1) /* field feedback: reverse yaw visual correction */
#define TARGET_M2_SIGN (-1) /* field feedback: reverse pitch visual correction */
#define TARGET_M1_MAX_STEP_CDEG 112L /* ~0.249 joint deg at 4.5 reduction */
#define TARGET_M2_MAX_STEP_CDEG 50L /* MOTOR 0.5deg; M2 reduction not assumed */
#define TARGET_M1_LIMIT_CDEG 11250L /* finite SEARCH quota only; no tracking angle gate */
#define TARGET_M1_MARGIN_CDEG 450L /* search sweep ~24 joint degrees each side */
#define TARGET_MOVE_PERIOD_MS 40U
#define TARGET_TRACK_MAX_RPM 25U /* motor shaft RPM, not gearbox output RPM */
#define TARGET_TRACK_ACCEL 100U
#define TARGET_M1_RPM_PER_100PX 40L
#define TARGET_M2_RPM_PER_100PX 25L
#define TARGET_DROPOUT_GRACE_MS 100U
#define TARGET_COORD_TIMEOUT_MS 300U
#define TARGET_MAX_FRAME_AGE_MS 80U
#define TARGET_MIN_REPORT_MS 15U
#define TARGET_CAMERA_GUARD_MS 120U
#define TARGET_QUIET_MS 200U
#define TARGET_RETRY_MS 500U
#define TARGET_PREP_TIMEOUT_MS 60000U
#define TARGET_SEARCH_TIMEOUT_MS 40000U
#define TARGET_SEARCH_ENABLED 1
#define TARGET_SCORE_MIN 50U
#define TARGET_TOL_PX 1
#define TARGET_STABLE_COUNT 5U
#define TARGET_STABLE_MS 200U
#define TARGET_SELECTED_COLOR 3U /* single target: blue */
#define TARGET_DONE_STOP_TIMEOUT_MS 3000U
#define TARGET_DONE_POLL_MS 50U
#define TARGET_DONE_STABLE_MS 200U
#define TARGET_LASER_PULSE_MS 1000U
#define TARGET_DONE_POSITION_TOL 40LL /* raw65536/rev, relative stationary window */
#define TARGET_RX_CAPACITY 256U
#endif
