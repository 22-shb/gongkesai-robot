#ifndef TURN_CONFIG_H
#define TURN_CONFIG_H

/* All angle values are degrees unless a name ends in _CDEG.  These are safe
 * starting values only; tune them from recorded, on-ground turn logs. */
/* SIGN CONVENTION -- KEEP UNCHANGED UNLESS A RAISED-WHEEL/IMU TEST PROVES IT
 * WRONG:
 *   - Turn controller internal positive angle/rate means a physical LEFT turn.
 *   - A physical RIGHT turn is therefore a negative Turn_* request.
 *   - Measured on this vehicle: a physical left turn makes BNO RVC yaw
 *     decrease, so the raw BNO value is multiplied by -1 below.
 *
 * A route or display may choose a different convention (for example,
 * right-positive +90/+180). Convert only at that module boundary; do not flip
 * this sign merely to change map notation, or the closed-loop correction and
 * motor direction will both be reversed. */
#define TURN_CONFIG_IMU_YAW_SIGN                 (-1.0f)
#define TURN_CONFIG_MAX_REQUEST_DEG              (180.0f)
#define TURN_CONFIG_MAX_WHEEL_RPM                (110U)
#define TURN_CONFIG_KP_RPM_PER_DEG               (1.0f)
#define TURN_CONFIG_KD_RPM_PER_DPS               (0.12f)
#define TURN_CONFIG_MIN_MOVING_RPM               (8.0f)
#define TURN_CONFIG_FINE_ZONE_DEG                 (3.0f)
#define TURN_CONFIG_FINE_MIN_RPM                  (1.0f)
#define TURN_CONFIG_FINE_CORRECTION_MAX_RPM       (5.0f)
#define TURN_CONFIG_MAX_CORRECTION_ERROR_DEG      (3.0f)
#define TURN_CONFIG_MAX_CORRECTION_ATTEMPTS       (2U)
#define TURN_CONFIG_MAX_RPM_PER_SEC              (40.0f)
#define TURN_CONFIG_MAX_DECEL_RPM_PER_SEC        (180.0f)
/* Requested precision threshold; on-ground accuracy still needs validation. */
#define TURN_CONFIG_ANGLE_TOLERANCE_DEG          (0.1f)
#define TURN_CONFIG_STOP_RATE_DEG_PER_SEC        (1.0f)
#define TURN_CONFIG_STOP_STABLE_MS               (300U)
#define TURN_CONFIG_IMU_TIMEOUT_MS               (250U)
#define TURN_CONFIG_PREPARE_TIMEOUT_MS           (1000U)
#define TURN_CONFIG_TASK_TIMEOUT_MS              (20000U)
#define TURN_CONFIG_MAX_SAMPLE_GAP_MS            (250U)
#define TURN_CONFIG_MAX_SAMPLE_DELTA_CDEG        (9000)
#define TURN_CONFIG_PREPARE_STABLE_SAMPLES       (3U)

#endif /* TURN_CONFIG_H */
