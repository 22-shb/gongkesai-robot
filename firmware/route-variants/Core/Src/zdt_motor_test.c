/**
  ******************************************************************************
  * @file    zdt_motor_test.c
  * @brief   Read-only discovery and optional bounded motion test for ZDT motors
  ******************************************************************************
  */

#include "zdt_motor_test.h"

#include "oled.h"

#include <stdio.h>
#include <string.h>

#define ZDT_TEST_REPLY_TIMEOUT_MS   (60U)
#define ZDT_TEST_EMM_ACCEL_GRADE    (100U)
#define ZDT_TEST_POSITION_TOL_DDEG  (20U)
#define ZDT_TEST_MOTION_MARGIN_MS   (1500U)
#define ZDT_TEST_MOTION_MAX_MS      (60000U)

static zdt_motor_probe_t motor_probe[ZDT_MOTOR_COUNT];
static zdt_motion_result_t motion_result;
static const char *const wheel_name[ZDT_MOTOR_COUNT] =
{
  "LF", "LR", "RF", "RR"
};

static uint64_t ZDT_AbsDiffI64(int64_t a, int64_t b)
{
  return (a >= b) ? (uint64_t)(a - b) : (uint64_t)(b - a);
}

static void ZDT_SetMotionResult(zdt_wheel_t wheel,
                                zdt_motion_stage_t stage,
                                HAL_StatusTypeDef status)
{
  motion_result.wheel = wheel;
  motion_result.stage = stage;
  motion_result.status = status;
}

static uint32_t ZDT_MotionTimeoutMs(float deg, float rpm)
{
  float magnitude_deg = (deg < 0.0f) ? -deg : deg;
  float magnitude_rpm = (rpm < 0.0f) ? -rpm : rpm;
  float duration_ms;

  if (magnitude_rpm > 3000.0f)
  {
    magnitude_rpm = 3000.0f;
  }

  duration_ms = (magnitude_deg * 1000.0f) / (6.0f * magnitude_rpm);
  duration_ms += magnitude_rpm *
                 (float)(256U - ZDT_TEST_EMM_ACCEL_GRADE) * 0.1f;
  duration_ms += (float)ZDT_TEST_MOTION_MARGIN_MS;

  if (duration_ms > (float)ZDT_TEST_MOTION_MAX_MS)
  {
    return ZDT_TEST_MOTION_MAX_MS;
  }
  return (uint32_t)duration_ms;
}

uint8_t ZDT_MotorTest_ProbeAll(void)
{
  uint8_t index;
  uint8_t ok_count = 0U;

  (void)memset(motor_probe, 0, sizeof(motor_probe));

  for (index = 0U; index < ZDT_MOTOR_COUNT; index++)
  {
    zdt_motor_probe_t *probe = &motor_probe[index];
    HAL_StatusTypeDef result;

    probe->wheel = (zdt_wheel_t)(index + 1U);
    if (!ZDT_WheelGetBusAddr(probe->wheel, &probe->bus, &probe->addr))
    {
      probe->status = ZDT_MOTOR_PROBE_ERROR;
      continue;
    }

    result = ZDT_ReadVersion(probe->bus, probe->addr, &probe->version,
                             ZDT_TEST_REPLY_TIMEOUT_MS);
    if (result == HAL_OK)
    {
      probe->status = ZDT_MOTOR_PROBE_OK;
      ok_count++;
    }
    else if (result == HAL_TIMEOUT)
    {
      probe->status = ZDT_MOTOR_PROBE_TIMEOUT;
    }
    else
    {
      probe->status = ZDT_MOTOR_PROBE_ERROR;
    }
  }

  return ok_count;
}

const zdt_motor_probe_t *ZDT_MotorTest_GetResults(void)
{
  return motor_probe;
}

void ZDT_MotorTest_ShowOnOLED(void)
{
  uint8_t index;
  uint8_t ok_count = 0U;
  char line[24];

  OLED_NewFrame();
  OLED_PrintASCIIString(0U, 0U, "ZDT READ-ONLY TEST", &afont8x6,
                        OLED_COLOR_NORMAL);

  for (index = 0U; index < ZDT_MOTOR_COUNT; index++)
  {
    const zdt_motor_probe_t *probe = &motor_probe[index];

    if (probe->status == ZDT_MOTOR_PROBE_OK)
    {
      ok_count++;
      (void)snprintf(line, sizeof(line), "%u %s U%u OK V%u",
                     (unsigned int)probe->addr, wheel_name[index],
                     (unsigned int)((probe->bus == ZDT_BUS_LEFT) ? 3U : 2U),
                     (unsigned int)probe->version.firmware_version);
    }
    else
    {
      const char *status = (probe->status == ZDT_MOTOR_PROBE_TIMEOUT) ?
                           "TIMEOUT" : "IO/FRAME";
      (void)snprintf(line, sizeof(line), "%u %s U%u %s",
                     (unsigned int)probe->addr, wheel_name[index],
                     (unsigned int)((probe->bus == ZDT_BUS_LEFT) ? 3U : 2U),
                     status);
    }

    OLED_PrintASCIIString(0U, (uint8_t)(10U + (index * 10U)), line, &afont8x6,
                          OLED_COLOR_NORMAL);
  }

  (void)snprintf(line, sizeof(line), "PASS %u/%u", (unsigned int)ok_count,
                 (unsigned int)ZDT_MOTOR_COUNT);
  OLED_PrintASCIIString(0U, 52U, line, &afont8x6, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

HAL_StatusTypeDef ZDT_MotorTest_Wiggle(float deg, float rpm)
{
  uint8_t index;
  uint16_t speed_rpm;
  uint32_t move_ddeg;
  uint32_t pulse_count;
  uint32_t timeout_ms;

  (void)memset(&motion_result, 0, sizeof(motion_result));
  motion_result.status = HAL_ERROR;

  if ((deg != deg) || (rpm != rpm) || (deg <= 0.0f) || (rpm <= 0.0f))
  {
    return HAL_ERROR;
  }

  if (rpm > 3000.0f)
  {
    rpm = 3000.0f;
  }
  speed_rpm = (uint16_t)(rpm + 0.5f);
  move_ddeg = ZDT_DegToDdeg(deg);
  pulse_count = (uint32_t)(((deg * (float)ZDT_EMM_PULSES_PER_REV) /
                            360.0f) + 0.5f);
  if ((speed_rpm == 0U) || (pulse_count == 0U) ||
      (move_ddeg <= ZDT_TEST_POSITION_TOL_DDEG))
  {
    return HAL_ERROR;
  }
  motion_result.requested_ddeg = move_ddeg;
  timeout_ms = ZDT_MotionTimeoutMs(deg, rpm);

  for (index = 0U; index < ZDT_MOTOR_COUNT; index++)
  {
    zdt_wheel_t wheel = motor_probe[index].wheel;
    int64_t start_ddeg;
    HAL_StatusTypeDef result;

    if (motor_probe[index].status != ZDT_MOTOR_PROBE_OK)
    {
      ZDT_SetMotionResult(wheel, ZDT_MOTION_NOT_RUN, HAL_ERROR);
      return HAL_ERROR;
    }
    ZDT_SetMotionResult(wheel, ZDT_MOTION_READ_START, HAL_BUSY);
    result = ZDT_WheelReadPosition(wheel, &start_ddeg,
                                   ZDT_TEST_REPLY_TIMEOUT_MS);
    if (result != HAL_OK)
    {
      ZDT_SetMotionResult(wheel, ZDT_MOTION_READ_START, result);
      return result;
    }
    motion_result.start_ddeg = start_ddeg;
    motion_result.latest_ddeg = start_ddeg;
    /* This test deliberately targets the Emm V5 protocol.  The 0x1A option
     * query belongs to the X-firmware diagnostic path and is not guaranteed
     * to be implemented by Emm firmware.  Requiring a reply here prevented
     * the enable and FD motion frames from ever being transmitted. */
    motion_result.option_flags = ZDT_OPTION_FIRMWARE_EMM;
    ZDT_SetMotionResult(wheel, ZDT_MOTION_ENABLE, HAL_BUSY);
    result = ZDT_WheelEnable(wheel, true);
    if (result != HAL_OK)
    {
      ZDT_SetMotionResult(wheel, ZDT_MOTION_ENABLE, result);
      return result;
    }
    result = ZDT_WheelReadStatusFlags(wheel, &motion_result.motor_flags,
                                      ZDT_TEST_REPLY_TIMEOUT_MS);
    if (result != HAL_OK)
    {
      ZDT_SetMotionResult(wheel, ZDT_MOTION_ENABLE, result);
      return result;
    }
    if ((motion_result.motor_flags & ZDT_STATUS_ENABLED) == 0U)
    {
      ZDT_SetMotionResult(wheel, ZDT_MOTION_ENABLE, HAL_ERROR);
      return HAL_ERROR;
    }
    /* Match the verified reference project: let enable settle before motion. */
    HAL_Delay(20U);
    ZDT_SetMotionResult(wheel, ZDT_MOTION_MOVE_OUT, HAL_BUSY);
    result = ZDT_WheelMovePositionEmm(wheel, ZDT_DIR_CW, speed_rpm,
                                      ZDT_TEST_EMM_ACCEL_GRADE,
                                      pulse_count, ZDT_MOVE_REL_NOW);
    if (result != HAL_OK)
    {
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_MOVE_OUT, result);
      return result;
    }

    ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_OUT, HAL_BUSY);
    /* Do not poll while moving. The verified Emm project leaves the bus quiet
     * after FD; the earlier single-wheel A/B test also succeeded this way. */
    HAL_Delay(timeout_ms);
    result = ZDT_WheelReadPosition(wheel, &motion_result.latest_ddeg,
                                   ZDT_TEST_REPLY_TIMEOUT_MS);
    if (result != HAL_OK)
    {
      (void)ZDT_WheelReadStatusFlags(wheel, &motion_result.motor_flags,
                                     ZDT_TEST_REPLY_TIMEOUT_MS);
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_OUT, result);
      return result;
    }
    if (ZDT_AbsDiffI64(motion_result.latest_ddeg, start_ddeg) < move_ddeg)
    {
      (void)ZDT_WheelReadStatusFlags(wheel, &motion_result.motor_flags,
                                     ZDT_TEST_REPLY_TIMEOUT_MS);
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_OUT, HAL_TIMEOUT);
      return HAL_TIMEOUT;
    }

    ZDT_SetMotionResult(wheel, ZDT_MOTION_MOVE_BACK, HAL_BUSY);
    result = ZDT_WheelMovePositionEmm(wheel, ZDT_DIR_CCW, speed_rpm,
                                      ZDT_TEST_EMM_ACCEL_GRADE,
                                      pulse_count, ZDT_MOVE_REL_NOW);
    if (result != HAL_OK)
    {
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_MOVE_BACK, result);
      return result;
    }

    ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_BACK, HAL_BUSY);
    HAL_Delay(timeout_ms);
    result = ZDT_WheelReadPosition(wheel, &motion_result.latest_ddeg,
                                   ZDT_TEST_REPLY_TIMEOUT_MS);
    if (result != HAL_OK)
    {
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_BACK, result);
      return result;
    }
    if (ZDT_AbsDiffI64(motion_result.latest_ddeg, start_ddeg) >
        ZDT_TEST_POSITION_TOL_DDEG)
    {
      (void)ZDT_WheelStop(wheel);
      ZDT_SetMotionResult(wheel, ZDT_MOTION_WAIT_BACK, HAL_TIMEOUT);
      return HAL_TIMEOUT;
    }
  }

  ZDT_SetMotionResult(ZDT_WHEEL_RR, ZDT_MOTION_DONE, HAL_OK);
  return HAL_OK;
}

HAL_StatusTypeDef ZDT_MotorTest_DriveDemo(uint16_t speed_rpm,
                                          uint8_t accel_grade,
                                          uint32_t speed_time_ms)
{
  HAL_StatusTypeDef status;

  if ((speed_rpm == 0U) || (speed_time_ms == 0U))
  {
    return HAL_ERROR;
  }

  status = ZDT_ChassisEnable(true);
  if (status != HAL_OK)
  {
    return status;
  }

  /* Phase 1: velocity mode. */
  status = ZDT_ChassisForwardSpeedEmm(speed_rpm, accel_grade);
  if (status != HAL_OK)
  {
    (void)ZDT_ChassisStop();
    return status;
  }
  HAL_Delay(speed_time_ms);
  status = ZDT_ChassisStop();
  if (status != HAL_OK)
  {
    return status;
  }

  HAL_Delay(500U);

  /* Phase 2: relative position mode, exactly one motor-shaft revolution. */
  status = ZDT_ChassisForwardPositionEmm(speed_rpm, accel_grade,
                                         ZDT_EMM_PULSES_PER_REV);
  if (status != HAL_OK)
  {
    (void)ZDT_ChassisStop();
  }
  return status;
}

const zdt_motion_result_t *ZDT_MotorTest_GetMotionResult(void)
{
  return &motion_result;
}

void ZDT_MotorTest_ShowMotionResultOnOLED(void)
{
  static const char *const stage_name[] =
  {
    "NOT RUN", "READ POS", "READ OPT", "ENABLE", "MOVE OUT",
    "WAIT OUT", "MOVE BACK", "WAIT BACK", "DONE"
  };
  const char *hal_name;
  const char *name = "??";
  int64_t delta = motion_result.latest_ddeg - motion_result.start_ddeg;
  uint64_t magnitude = (delta < 0) ? (uint64_t)(-delta) : (uint64_t)delta;
  char sign = (delta < 0) ? '-' : '+';
  char line[24];

  if (magnitude > UINT32_MAX)
  {
    magnitude = UINT32_MAX;
  }

  if ((motion_result.wheel >= ZDT_WHEEL_LF) &&
      (motion_result.wheel <= ZDT_WHEEL_RR))
  {
    name = wheel_name[(uint8_t)motion_result.wheel - 1U];
  }
  if (motion_result.status == HAL_OK)
  {
    hal_name = "OK";
  }
  else if (motion_result.status == HAL_TIMEOUT)
  {
    hal_name = "TIMEOUT";
  }
  else if (motion_result.status == HAL_BUSY)
  {
    hal_name = "BUSY";
  }
  else
  {
    hal_name = "ERROR";
  }

  OLED_NewFrame();
  OLED_PrintASCIIString(0U, 0U, "ZDT MOTION RESULT", &afont8x6,
                        OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "W:%u %s ST:%s",
                 (unsigned int)motion_result.wheel, name,
                 stage_name[(uint8_t)motion_result.stage]);
  OLED_PrintASCIIString(0U, 10U, line, &afont8x6, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "HAL:%s", hal_name);
  OLED_PrintASCIIString(0U, 20U, line, &afont8x6, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "DELTA:%c%lu.%lu DEG", sign,
                 (unsigned long)(magnitude / 10U),
                 (unsigned long)(magnitude % 10U));
  OLED_PrintASCIIString(0U, 30U, line, &afont8x6, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "FLG:%02X EN:%u ST:%u",
                 (unsigned int)motion_result.motor_flags,
                 (unsigned int)((motion_result.motor_flags &
                                 ZDT_STATUS_ENABLED) != 0U),
                 (unsigned int)((motion_result.motor_flags &
                                 (ZDT_STATUS_STALL |
                                  ZDT_STATUS_STALL_PROTECT)) != 0U));
  OLED_PrintASCIIString(0U, 40U, line, &afont8x6, OLED_COLOR_NORMAL);
  if (motion_result.control_reply_valid)
  {
    (void)snprintf(line, sizeof(line), "OPT:%02X FW:%s R:%02X",
                   (unsigned int)motion_result.option_flags,
                   ((motion_result.option_flags &
                     ZDT_OPTION_FIRMWARE_EMM) != 0U) ? "EMM" : "X",
                   (unsigned int)motion_result.control_reply);
  }
  else
  {
    (void)snprintf(line, sizeof(line), "OPT:%02X FW:%s R:--",
                   (unsigned int)motion_result.option_flags,
                   ((motion_result.option_flags &
                     ZDT_OPTION_FIRMWARE_EMM) != 0U) ? "EMM" : "X");
  }
  OLED_PrintASCIIString(0U, 50U, line, &afont8x6, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}
