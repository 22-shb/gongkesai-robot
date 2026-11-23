#include "arm_motor.h"
#include "usart.h"

#include <stddef.h>

static bool arm_initialized;

static bool ArmMotor_AxisValid(ArmMotorAxis axis)
{
  return (axis >= ARM_AXIS_BASE) && (axis <= ARM_AXIS_SHOULDER);
}

HAL_StatusTypeDef ArmMotor_Init(void)
{
  HAL_StatusTypeDef result;

  arm_initialized = false;
  if (huart4.Instance == NULL)
  {
    return HAL_ERROR;
  }
  /* Shared transport initialization requires the configured chassis UARTs.
   * It only resets software state and drains stale receive bytes. */
  result = ZDT_Init();
  arm_initialized = (result == HAL_OK);
  return result;
}

HAL_StatusTypeDef ArmMotor_ReadVersion(ArmMotorAxis axis, zdt_version_t *version)
{
  if (!arm_initialized || !ArmMotor_AxisValid(axis) || (version == NULL))
  {
    return HAL_ERROR;
  }
  return ZDT_ReadVersion(ZDT_BUS_ARM, (uint8_t)axis, version,
                          ARM_READ_TIMEOUT_MS);
}

HAL_StatusTypeDef ArmMotor_ReadAxis(ArmMotorAxis axis, ArmMotorReading *reading)
{
  ArmMotorReading sample;
  HAL_StatusTypeDef result;

  if (!arm_initialized || !ArmMotor_AxisValid(axis) || (reading == NULL))
  {
    return HAL_ERROR;
  }
  result = ZDT_ReadPosition(ZDT_BUS_ARM, (uint8_t)axis,
                             &sample.position_units, ARM_READ_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    return result;
  }
  result = ZDT_ReadEncoder(ZDT_BUS_ARM, (uint8_t)axis,
                            &sample.encoder_units, ARM_READ_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    return result;
  }
  result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)axis,
                                &sample.motor_flags, ARM_READ_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    return result;
  }
  sample.sample_tick_ms = HAL_GetTick();
  *reading = sample;
  return HAL_OK;
}

HAL_StatusTypeDef ArmMotor_ReadPose(ArmMotorPose *pose)
{
  ArmMotorPose sample;
  uint8_t index;
  HAL_StatusTypeDef result;

  if (!arm_initialized || (pose == NULL))
  {
    return HAL_ERROR;
  }
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    result = ArmMotor_ReadAxis((ArmMotorAxis)(index + 1U), &sample.axis[index]);
    if (result != HAL_OK)
    {
      return result;
    }
  }
  *pose = sample;
  return HAL_OK;
}

float ArmMotor_PositionDegrees(int64_t units)
{
  return (float)units * (360.0f / 65536.0f);
}

float ArmMotor_EncoderDegrees(uint16_t units)
{
  return (float)units * (360.0f / 65536.0f);
}
