#ifndef CHASSIS_MOTION_H
#define CHASSIS_MOTION_H

#include "stm32f4xx_hal.h"
#include "robot_config.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_MOTION_MIN_COMMAND_PERIOD_MS (30U)
#define CHASSIS_MOTION_EMM_ACCEL_GRADE        (40U)
#define CHASSIS_MOTION_STOP_MAX_ATTEMPTS      (2U)
#define CHASSIS_MOTION_STATUS_POLL_MS         (5U)
#define CHASSIS_MOTION_POSITION_START_GRACE_MS (100U)

typedef enum
{
  CHASSIS_DETAIL_NONE = 0,
  CHASSIS_DETAIL_STATUS_IO,
  CHASSIS_DETAIL_DRIVER_FLAGS,
  CHASSIS_DETAIL_WAIT_LIMIT,
  CHASSIS_DETAIL_POSITION_IO
} chassis_fault_detail_t;
typedef struct
{
  float wheel_rpm[4];
  uint32_t last_service_duration_ms;
  uint32_t longest_service_duration_ms;
  HAL_StatusTypeDef last_status;
  bool motion_pending;
  bool stop_pending;
  bool drivers_ready;
  bool last_command_was_stop;
  bool fault_latched; /* Cleared only by explicit ChassisMotion_Init(). */
  bool stop_confirmed;
  /* Fault context survives stop dispatch; wheel bits are LF/LR/RF/RR. */
  chassis_fault_detail_t fault_detail;
  uint8_t fault_wheel;
  uint8_t fault_flags;
  uint8_t position_seen_mask;
  uint8_t position_reached_mask;
  uint32_t wait_elapsed_ms;
  uint32_t wait_limit_ms;
} chassis_motion_status_t;

void ChassisMotion_Init(void);
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void);
HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf_rpm, float lr_rpm,
                                               float rf_rpm, float rr_rpm);
HAL_StatusTypeDef ChassisMotion_SubmitTurnRpm(float turn_rpm);
/* MOTOR-LEVEL SIGN CONVENTION: positive turn_rpm turns LEFT; negative turns
 * RIGHT.  This matches Turn_* and the navigation controller.  Do not change
 * it to match route/display notation; convert the sign at the caller boundary.
 * Both sides must remain forward during an arc. */
HAL_StatusTypeDef ChassisMotion_SubmitArcRpm(float forward_rpm,
                                             float turn_rpm);
HAL_StatusTypeDef ChassisMotion_ForwardDistanceMm(float distance_mm,
                                                  uint16_t speed_rpm,
                                                  uint8_t accel_grade);
HAL_StatusTypeDef ChassisMotion_StrafeDistanceMm(float distance_mm,
                                                 uint16_t speed_rpm,
                                                 uint8_t accel_grade);
HAL_StatusTypeDef ChassisMotion_MoveMm(float forward_mm, float strafe_mm,
                                       uint16_t speed_rpm, uint8_t accel_grade);
/* Drive forward along a clockwise arc. rotation_radius_mm is the calibrated
 * X-mecanum value (half wheelbase + half track). The center radius must be
 * larger than it so that both sides continue moving forward. */
HAL_StatusTypeDef ChassisMotion_ArcRight(float angle_deg,
                                         float center_radius_mm,
                                         float rotation_radius_mm,
                                         uint16_t outer_speed_rpm,
                                         uint8_t accel_grade);
uint32_t ChassisMotion_MoveDurationMs(float distance_mm, uint16_t speed_rpm);
HAL_StatusTypeDef ChassisMotion_WaitForMoveDone(uint32_t timeout_ms);
/* BUSY means still moving; each call reads at most one wheel. */
void ChassisMotion_BeginWait(uint32_t timeout_ms);
HAL_StatusTypeDef ChassisMotion_PollMoveDone(uint32_t now_ms);
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now_ms);
/* Capture the first wheel feedback fault before stopping clears motion. */
void ChassisMotion_ReportWheelFault(uint8_t wheel, chassis_fault_detail_t detail,
                                   uint8_t flags, HAL_StatusTypeDef status);
void ChassisMotion_RequestStop(void);
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now_ms);
void ChassisMotion_GetStatus(chassis_motion_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_MOTION_H */
