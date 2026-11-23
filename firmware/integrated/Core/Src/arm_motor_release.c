#include "arm_motor_release.h"
#include <stddef.h>
#include <string.h>

HAL_StatusTypeDef ArmMotorRelease_All(ArmMotorReleaseStatus *status)
{
  HAL_StatusTypeDef result;
  uint8_t index, attempt;

  if (status == NULL) { return HAL_ERROR; }
  memset(status, 0, sizeof(*status));
  status->result = HAL_OK;
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    status->axis_status[index] = HAL_BUSY;
  }
  /* A silent/misaddressed bus must not cause a blind release. */
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)(index + 1U),
                                  &status->flags[index], ARM_READ_TIMEOUT_MS);
    status->axis_status[index] = result;
    if (result != HAL_OK)
    {
      status->result = result;
      return result;
    }
  }
  /* Attempt every stop, but require all transmissions before any disable. */
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    result = ZDT_Stop(ZDT_BUS_ARM, (uint8_t)(index + 1U), ZDT_SYNC_NOW);
    status->axis_status[index] = result;
    if (result == HAL_OK)
    {
      status->stop_sent_mask |= (uint8_t)(1U << index);
    }
    else if (status->result == HAL_OK) { status->result = result; }
  }
  if (status->result != HAL_OK) { return status->result; }

  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    result = ZDT_Enable(ZDT_BUS_ARM, (uint8_t)(index + 1U), false, ZDT_SYNC_NOW);
    if (result == HAL_OK)
    {
      status->disable_sent_mask |= (uint8_t)(1U << index);
      /* Driver processing is asynchronous; verify without assuming TX=free. */
      for (attempt = 0U; attempt < 3U; attempt++)
      {
        HAL_Delay(20U);
        result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)(index + 1U),
                                      &status->flags[index], ARM_READ_TIMEOUT_MS);
        if (result != HAL_OK) { break; }
        if ((status->flags[index] & ZDT_STATUS_ENABLED) == 0U)
        {
          status->released_mask |= (uint8_t)(1U << index);
          break;
        }
      }
      if (result == HAL_OK && (status->flags[index] & ZDT_STATUS_ENABLED) != 0U)
      {
        result = HAL_ERROR;
      }
    }
    status->axis_status[index] = result;
    if (result != HAL_OK && status->result == HAL_OK) { status->result = result; }
  }
  return status->result;
}
