#include "chassis_motion.h"

#include "zdt_x42s.h"

#include <math.h>
#include <string.h>

typedef struct
{
  chassis_motion_status_t status;
  uint32_t last_dispatch_tick;
  uint8_t stop_attempts;
  uint32_t wait_started_tick;
  uint32_t wait_timeout_ms;
  uint32_t wait_poll_tick;
  uint32_t health_poll_tick;
  uint8_t wait_wheel;
  uint8_t health_wheel;
  uint8_t complete_sweeps;
  bool wait_active;
  bool sweep_all_at_position;
  bool saw_moving;
} chassis_motion_context_t;

static chassis_motion_context_t chassis;

static const zdt_wheel_t chassis_wheels[4] =
{
  ZDT_WHEEL_LF, ZDT_WHEEL_LR, ZDT_WHEEL_RF, ZDT_WHEEL_RR
};

static uint32_t ChassisMotion_Elapsed(uint32_t now_ms, uint32_t then_ms)
{
  return now_ms - then_ms;
}

static HAL_StatusTypeDef ChassisMotion_Fail(HAL_StatusTypeDef result)
{
  chassis.status.fault_latched = true;
  chassis.status.drivers_ready = false;
  chassis.status.last_status = result;
  chassis.wait_active = false;
  ChassisMotion_RequestStop();
  return result;
}

void ChassisMotion_ReportWheelFault(uint8_t wheel, chassis_fault_detail_t detail,
                                   uint8_t flags, HAL_StatusTypeDef status)
{
  if (chassis.status.fault_latched) return;
  chassis.status.fault_detail = detail;
  chassis.status.fault_wheel = wheel;
  chassis.status.fault_flags = flags;
  (void)ChassisMotion_Fail(status);
}

static HAL_StatusTypeDef ChassisMotion_CanSubmit(void)
{
  if (chassis.status.fault_latched)
  {
    return HAL_ERROR;
  }
  if (chassis.status.stop_pending)
  {
    return HAL_BUSY;
  }
  return HAL_OK;
}

static zdt_dir_t ChassisMotion_ForwardDirection(zdt_wheel_t wheel)
{
  /* Defaults match the existing validated forward-drive mapping.  Change this
   * function only after the raised-wheel direction test confirms an install
   * differs from the assumed left-CW/right-CCW convention. */
  return ((wheel == ZDT_WHEEL_RF) || (wheel == ZDT_WHEEL_RR)) ?
         ZDT_DIR_CCW : ZDT_DIR_CW;
}

static zdt_dir_t ChassisMotion_DirectionForSignedRpm(zdt_wheel_t wheel,
                                                      float signed_rpm)
{
  zdt_dir_t forward = ChassisMotion_ForwardDirection(wheel);

  if (signed_rpm >= 0.0f)
  {
    return forward;
  }
  return (forward == ZDT_DIR_CW) ? ZDT_DIR_CCW : ZDT_DIR_CW;
}

static HAL_StatusTypeDef ChassisMotion_TriggerBothBuses(void)
{
  HAL_StatusTypeDef left_status = ZDT_TriggerSync(ZDT_BUS_LEFT);
  HAL_StatusTypeDef right_status = ZDT_TriggerSync(ZDT_BUS_RIGHT);

  return (left_status != HAL_OK) ? left_status : right_status;
}

static HAL_StatusTypeDef ChassisMotion_SendSpeeds(void)
{
  uint8_t index;
  HAL_StatusTypeDef result = HAL_OK;

  for (index = 0U; index < 4U; index++)
  {
    zdt_bus_t bus;
    uint8_t addr;
    float rpm = chassis.status.wheel_rpm[index];
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(chassis_wheels[index], &bus, &addr))
    {
      result = HAL_ERROR;
      continue;
    }
    if (rpm == 0.0f)
    {
      /* A stationary wheel receives an explicit stop frame, not a zero-speed
       * motion frame whose Emm firmware semantics are driver-dependent. */
      status = ZDT_Stop(bus, addr, ZDT_SYNC_CACHE);
    }
    else
    {
      uint16_t magnitude = (uint16_t)(fabsf(rpm) + 0.5f);

      status = ZDT_SetSpeedEmm(bus, addr,
                               ChassisMotion_DirectionForSignedRpm(
                                   chassis_wheels[index], rpm),
                               magnitude, CHASSIS_MOTION_EMM_ACCEL_GRADE,
                               ZDT_SYNC_CACHE);
    }
    if ((status != HAL_OK) && (result == HAL_OK))
    {
      result = status;
    }
  }
  if (result != HAL_OK)
  {
    return result;
  }
  return ChassisMotion_TriggerBothBuses();
}

void ChassisMotion_Init(void)
{
  (void)memset(&chassis, 0, sizeof(chassis));
  chassis.status.last_status = HAL_OK;
}

HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void)
{
  uint8_t index;
  HAL_StatusTypeDef result;

  if (chassis.status.fault_latched)
  {
    return HAL_ERROR;
  }

  chassis.status.drivers_ready = false;
  result = ZDT_ChassisEnable(true);
  if (result != HAL_OK)
  {
    return ChassisMotion_Fail(result);
  }
  for (index = 0U; index < 4U; index++)
  {
    uint8_t flags = 0U;

    result = ZDT_WheelReadStatusFlags(chassis_wheels[index], &flags, 20U);
    if ((result != HAL_OK) || ((flags & ZDT_STATUS_ENABLED) == 0U) ||
        ((flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT)) != 0U))
    {
      return ChassisMotion_Fail((result == HAL_OK) ? HAL_ERROR : result);
    }
  }
  chassis.status.drivers_ready = true;
  chassis.status.last_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf_rpm, float lr_rpm,
                                               float rf_rpm, float rr_rpm)
{
  const float values[4] = {lf_rpm, lr_rpm, rf_rpm, rr_rpm};
  uint8_t index;

  for (index = 0U; index < 4U; index++)
  {
    if (!isfinite(values[index]) ||
        (fabsf(values[index]) > ROBOT_MAX_WHEEL_RPM))
    {
      return HAL_ERROR;
    }
  }
  if ((lf_rpm == 0.0f) && (lr_rpm == 0.0f) &&
      (rf_rpm == 0.0f) && (rr_rpm == 0.0f))
  {
    ChassisMotion_RequestStop();
    return HAL_OK;
  }

  if (ChassisMotion_CanSubmit() != HAL_OK)
  {
    return ChassisMotion_CanSubmit();
  }

  (void)memcpy(chassis.status.wheel_rpm, values, sizeof(values));
  chassis.status.motion_pending = true;
  chassis.status.stop_confirmed = false;
  chassis.stop_attempts = 0U;
  return HAL_OK;
}

HAL_StatusTypeDef ChassisMotion_SubmitTurnRpm(float turn_rpm)
{
  if (!isfinite(turn_rpm))
  {
    return HAL_ERROR;
  }
  /* Positive command is a vehicle-frame left turn. */
  return ChassisMotion_SubmitWheelRpm(-turn_rpm, -turn_rpm,
                                      turn_rpm, turn_rpm);
}

HAL_StatusTypeDef ChassisMotion_SubmitArcRpm(float forward_rpm,
                                             float turn_rpm)
{
  float left_rpm;
  float right_rpm;

  if (!isfinite(forward_rpm) || !isfinite(turn_rpm) ||
      (forward_rpm <= 0.0f))
  {
    return HAL_ERROR;
  }
  left_rpm = forward_rpm - turn_rpm;
  right_rpm = forward_rpm + turn_rpm;
  if ((left_rpm <= 0.0f) || (right_rpm <= 0.0f) ||
      (left_rpm > ROBOT_MAX_WHEEL_RPM) ||
      (right_rpm > ROBOT_MAX_WHEEL_RPM))
  {
    return HAL_ERROR;
  }
  return ChassisMotion_SubmitWheelRpm(left_rpm, left_rpm,
                                      right_rpm, right_rpm);
}

static uint32_t ChassisMotion_MmToPulses(float distance_mm)
{
  float circumference_mm;
  float wheel_revolutions;
  float motor_revolutions;
  float pulses_float;

  if (!isfinite(distance_mm) || (distance_mm <= 0.0f))
  {
    return 0U;
  }

  circumference_mm = 3.14159265f * ROBOT_WHEEL_DIAMETER_MM;
  if (circumference_mm <= 0.0f)
  {
    return 0U;
  }

  wheel_revolutions = distance_mm / circumference_mm;
  motor_revolutions = wheel_revolutions * ROBOT_GEAR_RATIO;
  pulses_float = motor_revolutions * (float)ZDT_EMM_PULSES_PER_REV;

  if (pulses_float >= 4294967295.0f)
  {
    return 0U;
  }
  return (uint32_t)(pulses_float + 0.5f);
}

HAL_StatusTypeDef ChassisMotion_ForwardDistanceMm(float distance_mm,
                                                  uint16_t speed_rpm,
                                                  uint8_t accel_grade)
{
  uint32_t pulses = ChassisMotion_MmToPulses(distance_mm);
  HAL_StatusTypeDef result;

  if ((pulses == 0U) || (speed_rpm == 0U))
  {
    return HAL_ERROR;
  }

  result = ChassisMotion_CanSubmit();
  if (result != HAL_OK)
  {
    return result;
  }

  /* Command all four wheels the same pulse count in position mode.  The
   * motors' closed-loop encoders complete the move and hold position. */
  chassis.status.stop_confirmed = false;
  result = ZDT_ChassisForwardPositionEmm(speed_rpm, accel_grade, pulses);
  return (result == HAL_OK) ? HAL_OK : ChassisMotion_Fail(result);
}

static zdt_dir_t ChassisMotion_StrafeDirection(zdt_wheel_t wheel, bool left)
{
  /* Mecanum strafe: one diagonal (LF/RR) runs opposite to forward while the
   * other (LR/RF) runs forward, producing a lateral move.  "left" reverses the
   * LF/RR diagonal.  Whether this actually moves the chassis left or right	
   * depends on the roller orientation on the physical wheels; if the ground
   * check shows the wrong side, negate the distance instead of editing here. */
  zdt_dir_t forward = ChassisMotion_ForwardDirection(wheel);
  bool is_lf_rr = (wheel == ZDT_WHEEL_LF) || (wheel == ZDT_WHEEL_RR);
  bool reverse = left ? is_lf_rr : !is_lf_rr;

  if (!reverse)
  {
    return forward;
  }
  return (forward == ZDT_DIR_CW) ? ZDT_DIR_CCW : ZDT_DIR_CW;
}

HAL_StatusTypeDef ChassisMotion_StrafeDistanceMm(float distance_mm,
                                                 uint16_t speed_rpm,
                                                 uint8_t accel_grade)
{
  uint32_t pulses = ChassisMotion_MmToPulses(fabsf(distance_mm));
  bool left = (distance_mm >= 0.0f);
  uint8_t index;
  HAL_StatusTypeDef result;

  if ((pulses == 0U) || (speed_rpm == 0U))
  {
    return HAL_ERROR;
  }

  result = ChassisMotion_CanSubmit();
  if (result != HAL_OK)
  {
    return result;
  }
  chassis.status.stop_confirmed = false;

  for (index = 0U; index < 4U; index++)
  {
    zdt_bus_t bus;
    uint8_t addr;
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(chassis_wheels[index], &bus, &addr))
    {
      return ChassisMotion_Fail(HAL_ERROR);
    }
    status = ZDT_MovePositionEmm(bus, addr,
                                 ChassisMotion_StrafeDirection(
                                     chassis_wheels[index], left),
                                 speed_rpm, accel_grade, pulses,
                                 ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE);
    if (status != HAL_OK)
    {
      return ChassisMotion_Fail(status);
    }
    HAL_Delay(10U);
  }
  result = ChassisMotion_TriggerBothBuses();
  return (result == HAL_OK) ? HAL_OK : ChassisMotion_Fail(result);
}

HAL_StatusTypeDef ChassisMotion_MoveMm(float forward_mm, float strafe_mm,
                                       uint16_t speed_rpm, uint8_t accel_grade)
{
  /* Mecanum inverse kinematics: vehicle-frame (forward, strafe-left) maps to
   * per-wheel displacement.  Positive strafe = left.  A 45-degree diagonal is
   * just equal forward and strafe components. */
  const float wheel_mm[4] =
  {
    forward_mm - strafe_mm,  /* LF */
    forward_mm + strafe_mm,  /* LR */
    forward_mm + strafe_mm,  /* RF */
    forward_mm - strafe_mm   /* RR */
  };
  uint8_t index;
  HAL_StatusTypeDef result;

  if ((speed_rpm == 0U) || !isfinite(forward_mm) || !isfinite(strafe_mm))
  {
    return HAL_ERROR;
  }
  result = ChassisMotion_CanSubmit();
  if (result != HAL_OK)
  {
    return result;
  }
  chassis.status.stop_confirmed = false;

  for (index = 0U; index < 4U; index++)
  {
    zdt_bus_t bus;
    uint8_t addr;
    zdt_dir_t dir;
    uint32_t pulses;
    float mm = wheel_mm[index];

    pulses = ChassisMotion_MmToPulses(fabsf(mm));
    if (pulses == 0U)
    {
      continue;  /* this wheel is stationary for this move */
    }
    if (!ZDT_WheelGetBusAddr(chassis_wheels[index], &bus, &addr))
    {
      return ChassisMotion_Fail(HAL_ERROR);
    }

    dir = ChassisMotion_ForwardDirection(chassis_wheels[index]);
    if (mm < 0.0f)
    {
      dir = (dir == ZDT_DIR_CW) ? ZDT_DIR_CCW : ZDT_DIR_CW;
    }

    if (ZDT_MovePositionEmm(bus, addr, dir, speed_rpm, accel_grade, pulses,
                            ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE) != HAL_OK)
    {
      return ChassisMotion_Fail(HAL_ERROR);
    }
    HAL_Delay(10U);
  }
  result = ChassisMotion_TriggerBothBuses();
  return (result == HAL_OK) ? HAL_OK : ChassisMotion_Fail(result);
}

HAL_StatusTypeDef ChassisMotion_ArcRight(float angle_deg,
                                         float center_radius_mm,
                                         float rotation_radius_mm,
                                         uint16_t outer_speed_rpm,
                                         uint8_t accel_grade)
{
  float angle_rad;
  float left_mm;
  float right_mm;
  float inner_speed_float;
  uint16_t inner_speed_rpm;
  uint32_t left_pulses;
  uint32_t right_pulses;
  uint8_t index;
  HAL_StatusTypeDef result;

  if (!isfinite(angle_deg) || !isfinite(center_radius_mm) ||
      !isfinite(rotation_radius_mm) || (angle_deg <= 0.0f) ||
      (angle_deg > 360.0f) || (rotation_radius_mm <= 0.0f) ||
      (center_radius_mm <= rotation_radius_mm) ||
      (outer_speed_rpm == 0U) ||
      ((float)outer_speed_rpm > ROBOT_MAX_WHEEL_RPM))
  {
    return HAL_ERROR;
  }

  angle_rad = angle_deg * (3.14159265f / 180.0f);
  left_mm = angle_rad * (center_radius_mm + rotation_radius_mm);
  right_mm = angle_rad * (center_radius_mm - rotation_radius_mm);
  left_pulses = ChassisMotion_MmToPulses(left_mm);
  right_pulses = ChassisMotion_MmToPulses(right_mm);
  inner_speed_float = (float)outer_speed_rpm * (right_mm / left_mm);
  inner_speed_rpm = (uint16_t)(inner_speed_float + 0.5f);
  if (inner_speed_rpm == 0U)
  {
    inner_speed_rpm = 1U;
  }
  if ((left_pulses == 0U) || (right_pulses == 0U))
  {
    return HAL_ERROR;
  }

  result = ChassisMotion_CanSubmit();
  if (result != HAL_OK)
  {
    return result;
  }
  chassis.status.stop_confirmed = false;

  for (index = 0U; index < 4U; index++)
  {
    zdt_bus_t bus;
    uint8_t addr;
    bool is_left = (index < 2U);
    uint16_t speed_rpm = is_left ? outer_speed_rpm : inner_speed_rpm;
    uint32_t pulses = is_left ? left_pulses : right_pulses;
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(chassis_wheels[index], &bus, &addr))
    {
      return ChassisMotion_Fail(HAL_ERROR);
    }
    status = ZDT_MovePositionEmm(bus, addr,
                                 ChassisMotion_ForwardDirection(
                                     chassis_wheels[index]),
                                 speed_rpm, accel_grade, pulses,
                                 ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE);
    if (status != HAL_OK)
    {
      return ChassisMotion_Fail(status);
    }
    HAL_Delay(10U);
  }
  result = ChassisMotion_TriggerBothBuses();
  return (result == HAL_OK) ? HAL_OK : ChassisMotion_Fail(result);
}

uint32_t ChassisMotion_MoveDurationMs(float distance_mm, uint16_t speed_rpm)
{
  float circumference_mm = 3.14159265f * ROBOT_WHEEL_DIAMETER_MM;
  float wheel_revolutions;
  float motor_revolutions;
  float seconds;

  if ((circumference_mm <= 0.0f) || (speed_rpm == 0U))
  {
    return 0U;
  }

  wheel_revolutions = fabsf(distance_mm) / circumference_mm;
  motor_revolutions = wheel_revolutions * ROBOT_GEAR_RATIO;
  seconds = motor_revolutions / ((float)speed_rpm / 60.0f);

  /* Emm nonzero acc changes 1 RPM per (256-acc)*50us. For a trapezoid,
   * total travel time is d/v + v/a; it also bounds a short triangular move.
   * Acc=0 has no programmed ramp. Keep a separate 2s settling allowance. */
  if (CHASSIS_MOTION_EMM_ACCEL_GRADE != 0U)
    seconds += (float)speed_rpm *
        (float)(256U - CHASSIS_MOTION_EMM_ACCEL_GRADE) * 0.00005f;

  /* +2 s is now exclusively command/position settling allowance. */
  return (uint32_t)((seconds * 1000.0f) + 2000.0f);
}

HAL_StatusTypeDef ChassisMotion_WaitForMoveDone(uint32_t timeout_ms)
{
  HAL_StatusTypeDef result;
  /* Compatibility only. The map uses BeginWait/PollMoveDone in its loop. */
  ChassisMotion_BeginWait(timeout_ms);
  do
  {
    result = ChassisMotion_PollMoveDone(HAL_GetTick());
    if (result == HAL_BUSY)
    {
      HAL_Delay(1U);
    }
  } while (result == HAL_BUSY);
  if (result != HAL_OK)
  {
    (void)ChassisMotion_Service(HAL_GetTick());
  }
  return result;
}

static HAL_StatusTypeDef ChassisMotion_ReadHealthyFlags(uint8_t wheel,
                                                        uint8_t *flags)
{
  HAL_StatusTypeDef result = ZDT_WheelReadStatusFlags(
      chassis_wheels[wheel], flags, 20U);
  if (result != HAL_OK)
  {
    chassis.status.fault_detail = CHASSIS_DETAIL_STATUS_IO;
    chassis.status.fault_wheel = wheel;
    return ChassisMotion_Fail(result);
  }
  chassis.status.position_seen_mask |= (uint8_t)(1U << wheel);
  if ((*flags & ZDT_STATUS_IN_POSITION) != 0U)
    chassis.status.position_reached_mask |= (uint8_t)(1U << wheel);
  else
    chassis.status.position_reached_mask &= (uint8_t)~(1U << wheel);
  if (((*flags & ZDT_STATUS_ENABLED) == 0U) ||
      ((*flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT)) != 0U))
  {
    chassis.status.fault_detail = CHASSIS_DETAIL_DRIVER_FLAGS;
    chassis.status.fault_wheel = wheel;
    chassis.status.fault_flags = *flags;
    return ChassisMotion_Fail(HAL_ERROR);
  }
  return HAL_OK;
}

void ChassisMotion_BeginWait(uint32_t timeout_ms)
{
  chassis.status.fault_detail = CHASSIS_DETAIL_NONE;
  chassis.status.position_seen_mask = 0U;
  chassis.status.position_reached_mask = 0U;
  chassis.status.wait_elapsed_ms = 0U;
  chassis.status.wait_limit_ms = timeout_ms;
  chassis.wait_started_tick = HAL_GetTick();
  chassis.wait_timeout_ms = timeout_ms;
  chassis.wait_poll_tick = chassis.wait_started_tick -
                           CHASSIS_MOTION_STATUS_POLL_MS;
  chassis.wait_wheel = 0U;
  chassis.complete_sweeps = 0U;
  chassis.sweep_all_at_position = true;
  chassis.saw_moving = false;
  chassis.wait_active = true;
}

HAL_StatusTypeDef ChassisMotion_PollMoveDone(uint32_t now_ms)
{
  uint8_t flags = 0U;
  HAL_StatusTypeDef result;
  if (chassis.status.fault_latched)
  {
    return HAL_ERROR;
  }
  if (!chassis.wait_active)
  {
    return HAL_ERROR;
  }
  chassis.status.wait_elapsed_ms = now_ms - chassis.wait_started_tick;
  if ((now_ms - chassis.wait_started_tick) >= chassis.wait_timeout_ms)
  {
    chassis.status.fault_detail = CHASSIS_DETAIL_WAIT_LIMIT;
    return ChassisMotion_Fail(HAL_TIMEOUT);
  }
  if ((now_ms - chassis.wait_poll_tick) < CHASSIS_MOTION_STATUS_POLL_MS)
  {
    return HAL_BUSY;
  }
  result = ChassisMotion_ReadHealthyFlags(chassis.wait_wheel, &flags);
  chassis.wait_poll_tick = HAL_GetTick();
  if (result != HAL_OK)
  {
    return result;
  }
  if ((flags & ZDT_STATUS_IN_POSITION) == 0U)
  {
    chassis.sweep_all_at_position = false;
    chassis.saw_moving = true;
  }
  chassis.wait_wheel++;
  if (chassis.wait_wheel == 4U)
  {
    chassis.wait_wheel = 0U;
    if (chassis.sweep_all_at_position)
    {
      if (chassis.complete_sweeps < 2U)
      {
        chassis.complete_sweeps++;
      }
      if ((chassis.saw_moving || (chassis.complete_sweeps >= 2U)) &&
          ((HAL_GetTick() - chassis.wait_started_tick) >=
           CHASSIS_MOTION_POSITION_START_GRACE_MS))
      {
        chassis.wait_active = false;
        return HAL_OK;
      }
    }
    else
    {
      chassis.complete_sweeps = 0U;
    }
    chassis.sweep_all_at_position = true;
  }
  return HAL_BUSY;
}

HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now_ms)
{
  uint8_t flags = 0U;
  HAL_StatusTypeDef result;
  if (chassis.status.fault_latched)
  {
    return HAL_ERROR;
  }
  if ((now_ms - chassis.health_poll_tick) < ROBOT_DRIVE_POLL_PERIOD_MS)
  {
    return HAL_BUSY;
  }
  result = ChassisMotion_ReadHealthyFlags(chassis.health_wheel, &flags);
  chassis.health_poll_tick = HAL_GetTick();
  chassis.health_wheel = (uint8_t)((chassis.health_wheel + 1U) % 4U);
  return result;
}

void ChassisMotion_RequestStop(void)
{
  (void)memset(chassis.status.wheel_rpm, 0, sizeof(chassis.status.wheel_rpm));
  chassis.status.motion_pending = false;
  if (!chassis.status.stop_pending)
  {
    chassis.stop_attempts = 0U;
  }
  chassis.status.stop_pending = true;
  chassis.status.stop_confirmed = false;
  chassis.wait_active = false;
}

HAL_StatusTypeDef ChassisMotion_Service(uint32_t now_ms)
{
  HAL_StatusTypeDef result;
  uint32_t started_tick;

  if (!chassis.status.stop_pending && !chassis.status.motion_pending)
  {
    return HAL_OK;
  }
  if (!chassis.status.stop_pending &&
      (ChassisMotion_Elapsed(now_ms, chassis.last_dispatch_tick) <
       CHASSIS_MOTION_MIN_COMMAND_PERIOD_MS))
  {
    return HAL_OK;
  }
  if (chassis.status.stop_pending && (chassis.stop_attempts > 0U) &&
      ((now_ms - chassis.last_dispatch_tick) <
       CHASSIS_MOTION_MIN_COMMAND_PERIOD_MS))
  {
    return HAL_OK;
  }

  started_tick = HAL_GetTick();
  if (chassis.status.stop_pending)
  {
    result = ZDT_ChassisStop();
    if (chassis.stop_attempts < CHASSIS_MOTION_STOP_MAX_ATTEMPTS)
    {
      chassis.stop_attempts++;
    }
    if (result == HAL_OK)
    {
      chassis.status.stop_pending = false;
      chassis.status.stop_confirmed = true;
    }
    else
    {
      /* Do not abandon the stop after two attempts or accept new movement. */
      (void)ChassisMotion_Fail(result);
    }
    chassis.status.last_command_was_stop = true;
  }
  else
  {
    result = ChassisMotion_SendSpeeds();
    if (result == HAL_OK)
    {
      chassis.status.motion_pending = false;
    }
    else
    {
      (void)ChassisMotion_Fail(result);
    }
    chassis.status.last_command_was_stop = false;
  }

  chassis.status.last_service_duration_ms = HAL_GetTick() - started_tick;
  if (chassis.status.last_service_duration_ms >
      chassis.status.longest_service_duration_ms)
  {
    chassis.status.longest_service_duration_ms =
        chassis.status.last_service_duration_ms;
  }
  chassis.status.last_status = result;
  chassis.last_dispatch_tick = HAL_GetTick();
  return result;
}

void ChassisMotion_GetStatus(chassis_motion_status_t *status)
{
  if (status != NULL)
  {
    *status = chassis.status;
  }
}
