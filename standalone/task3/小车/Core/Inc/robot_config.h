#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Values below are commissioning defaults, not measured guarantees. */
#define ROBOT_WHEEL_DIAMETER_MM          (80.0f)
#define ROBOT_GEAR_RATIO                 (1.0f)
/* Emm 0x36 cumulative position: 65536 raw units per motor revolution.
 * X firmware's 0.1 degree unit does NOT apply to this Emm-controlled chassis.
 * Keep this independent of the 3200-pulse/rev Emm position COMMAND unit. */
#define ROBOT_MOTOR_POSITION_DEG_PER_LSB (360.0f / 65536.0f)
#define ROBOT_MAX_WHEEL_RPM              (120.0f)
#define ROBOT_DRIVE_FEEDBACK_TIMEOUT_MS  (500U)
#define ROBOT_DRIVE_POLL_PERIOD_MS       (20U)
#define ROBOT_DRIVE_REPLY_TIMEOUT_MS     (20U)
#define ROBOT_IMU_TIMEOUT_MS             (250U)
/* Navigation/IMU internal convention is LEFT-positive, matching Turn_* and
 * ChassisMotion_SubmitTurnRpm().  Keep this independent from any map-level
 * right-positive notation.  Change only after a physical IMU direction test. */
#define ROBOT_IMU_YAW_SIGN               (-1.0f)

/* Convert raw motor position into the vehicle frame where forward is +. */
#define ROBOT_LF_POSITION_SIGN            (1.0f)
#define ROBOT_LR_POSITION_SIGN            (1.0f)
#define ROBOT_RF_POSITION_SIGN           (-1.0f)
#define ROBOT_RR_POSITION_SIGN           (-1.0f)

#define ROBOT_HEADING_OUTER_KP_DPS_PER_DEG (3.0f)
#define ROBOT_HEADING_OUTER_KI_DPS_PER_DEG_S (0.0f)
#define ROBOT_HEADING_OUTER_KD_DPS_S_PER_DEG (0.0f)
#define ROBOT_HEADING_RATE_KP_RPM_PER_DPS (0.45f)
#define ROBOT_HEADING_RATE_KI_RPM_PER_DEG (0.02f)
#define ROBOT_HEADING_RATE_KD_RPM_S_PER_DPS (0.0f)
#define ROBOT_HEADING_MAX_RATE_DPS        (90.0f)
#define ROBOT_HEADING_MAX_CORRECTION_RPM  (30.0f)
#define ROBOT_HEADING_INTEGRAL_LIMIT      (100.0f)
/* Emm speed commands use whole RPM. At low angular rate, keep corrections
 * outside the heading window large enough to survive command rounding. */
#define ROBOT_HEADING_MIN_CORRECTION_RPM  (1.0f)
#define ROBOT_HEADING_FINE_RATE_DPS       (1.0f)

#define ROBOT_MOTION_DISTANCE_TOLERANCE_MM (8.0f)
#define ROBOT_MOTION_HEADING_TOLERANCE_DEG (0.2f)
#define ROBOT_MOTION_TURN_TOLERANCE_DEG    (1.5f)
#define ROBOT_MOTION_STABLE_CYCLES          (5U)
#define ROBOT_MOTION_STABLE_TIME_MS          (100U)
#define ROBOT_MOTION_TASK_TIMEOUT_MS        (30000U)
#define ROBOT_MOTION_SETTLE_MS              (200U)
#define ROBOT_MOTION_ACCEL_RPM_PER_S         (80.0f)
/* Restore gradual commands; endpoint braking uses the same slew estimate. */
#define ROBOT_COMMAND_RAMP_ENABLED           (1)
#define ROBOT_MOTION_MIN_RPM                 (8.0f)
#define ROBOT_MOTION_DECEL_DISTANCE_MM       (150.0f)
/* Command dispatch and staggered wheel feedback allowance for braking. */
#define ROBOT_MOTION_BRAKE_MARGIN_MS          (150U)

#endif /* ROBOT_CONFIG_H */
