#ifndef ARM_MOTOR_RELEASE_H
#define ARM_MOTOR_RELEASE_H

#include "arm_motor.h"

/* Pure read-only and motion targets leave this off. Only the explicit hand
 * teaching project enables it, with the arm mechanically supported. */
#ifndef ARM_MANUAL_RELEASE_ON_BOOT
#define ARM_MANUAL_RELEASE_ON_BOOT (0)
#endif

typedef struct
{
  HAL_StatusTypeDef result;
  HAL_StatusTypeDef axis_status[ARM_MOTOR_COUNT];
  uint8_t stop_sent_mask;
  uint8_t disable_sent_mask;
  uint8_t released_mask;
  uint8_t flags[ARM_MOTOR_COUNT];
} ArmMotorReleaseStatus;

/* Main-loop only, after ArmMotor_Init. Queries all three before any writes,
 * stops all before disabling any, then verifies each driver's enabled bit.
 * No movement, enabling, coordinate clearing or persistent writes. Failures
 * may leave some axes released; there is no automatic relock or retry. */
HAL_StatusTypeDef ArmMotorRelease_All(ArmMotorReleaseStatus *status);

#endif
