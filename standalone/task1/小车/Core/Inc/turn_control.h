#ifndef TURN_CONTROL_H
#define TURN_CONTROL_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  TURN_STATE_IDLE = 0,
  TURN_STATE_PREPARING,
  TURN_STATE_TURNING,
  TURN_STATE_STOPPING,
  TURN_STATE_DONE,
  TURN_STATE_FAULT
} turn_state_t;

typedef enum
{
  TURN_FAULT_NONE = 0,
  TURN_FAULT_INVALID_ARGUMENT,
  TURN_FAULT_PREPARE_TIMEOUT,
  TURN_FAULT_IMU_TIMEOUT,
  TURN_FAULT_IMU_GAP,
  TURN_FAULT_IMU_JUMP,
  TURN_FAULT_TASK_TIMEOUT,
  TURN_FAULT_FINAL_ERROR,
  TURN_FAULT_MOTOR_COMMUNICATION,
  TURN_FAULT_STOP_REQUESTED
} turn_fault_t;

typedef struct
{
  turn_state_t state;
  turn_fault_t fault;
  float requested_angle_deg;
  float current_yaw_deg;
  float turned_angle_deg;
  float remaining_angle_deg;
  float output_wheel_rpm;
  float yaw_rate_deg_per_sec;
  uint32_t imu_age_ms;
  bool stop_requested;
  bool fine_correction;
} turn_status_t;

void Turn_Init(void);
HAL_StatusTypeDef Turn_StartRelative(float angle_deg, uint16_t max_wheel_rpm);
void Turn_OnImuSample(int16_t yaw_cdeg, uint32_t sample_tick);
void Turn_Update(uint32_t now_ms);
void Turn_Stop(void);
void Turn_OnMotionFault(uint32_t now_ms);
void Turn_GetStatus(turn_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* TURN_CONTROL_H */
