#include "drivebase.h"

#include "chassis_motion.h"
#include "robot_config.h"
#include "zdt_x42s.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
  DriveFeedback feedback;
  int64_t origin_units[DRIVE_WHEEL_COUNT];
  int64_t previous_units[DRIVE_WHEEL_COUNT];
  uint32_t previous_tick[DRIVE_WHEEL_COUNT];
  uint32_t last_poll_ms;
  uint8_t next_wheel;
  bool initialized;
  bool fault_latched;
  bool has_origin;
  bool has_previous[DRIVE_WHEEL_COUNT];
} drive_context_t;

static drive_context_t drive;

static const zdt_wheel_t drive_zdt_wheels[DRIVE_WHEEL_COUNT] =
{
  ZDT_WHEEL_LF, ZDT_WHEEL_LR, ZDT_WHEEL_RF, ZDT_WHEEL_RR
};

static float drive_position_sign(DriveWheel wheel)
{
  static const float signs[DRIVE_WHEEL_COUNT] =
  {
    ROBOT_LF_POSITION_SIGN, ROBOT_LR_POSITION_SIGN,
    ROBOT_RF_POSITION_SIGN, ROBOT_RR_POSITION_SIGN
  };

  return ((unsigned int)wheel < DRIVE_WHEEL_COUNT) ? signs[wheel] : 0.0f;
}

static float drive_clamp_rpm(float rpm)
{
  if (!isfinite(rpm))
  {
    return 0.0f;
  }
  if (rpm > ROBOT_MAX_WHEEL_RPM)
  {
    return ROBOT_MAX_WHEEL_RPM;
  }
  if (rpm < -ROBOT_MAX_WHEEL_RPM)
  {
    return -ROBOT_MAX_WHEEL_RPM;
  }
  return rpm;
}

float drive_position_units_to_mm(DriveWheel wheel, int64_t units)
{
  float motor_deg;
  float wheel_revolutions;

  if ((unsigned int)wheel >= DRIVE_WHEEL_COUNT)
  {
    return 0.0f;
  }
  motor_deg = (float)units * ROBOT_MOTOR_POSITION_DEG_PER_LSB *
              drive_position_sign(wheel);
  wheel_revolutions = motor_deg / (360.0f * ROBOT_GEAR_RATIO);
  return wheel_revolutions * 3.14159265f * ROBOT_WHEEL_DIAMETER_MM;
}

static void drive_update_distances(void)
{
  uint8_t index;

  for (index = 0U; index < DRIVE_WHEEL_COUNT; index++)
  {
    drive.feedback.distance_mm[index] = drive_position_units_to_mm(
        (DriveWheel)index,
        drive.feedback.pos_count[index] - drive.origin_units[index]);
  }
  drive.feedback.left_distance_mm =
      0.5f * (drive.feedback.distance_mm[DRIVE_WHEEL_LF] +
              drive.feedback.distance_mm[DRIVE_WHEEL_LR]);
  drive.feedback.right_distance_mm =
      0.5f * (drive.feedback.distance_mm[DRIVE_WHEEL_RF] +
              drive.feedback.distance_mm[DRIVE_WHEEL_RR]);
  drive.feedback.segment_distance_mm =
      0.5f * (drive.feedback.left_distance_mm +
              drive.feedback.right_distance_mm);
}

bool drive_init(void)
{
  (void)memset(&drive, 0, sizeof(drive));
  ChassisMotion_Init();
  drive.initialized = (ChassisMotion_EnableAndVerify() == HAL_OK);
  return drive.initialized;
}

void drive_update(uint32_t now_ms)
{
  DriveWheel wheel;
  int64_t position;
  uint8_t flags = 0U;
  HAL_StatusTypeDef position_status;
  HAL_StatusTypeDef flags_status;
  uint8_t index;

  chassis_motion_status_t chassis_status;
  HAL_StatusTypeDef service_status = ChassisMotion_Service(HAL_GetTick());
  ChassisMotion_GetStatus(&chassis_status);
  if ((service_status != HAL_OK) || chassis_status.fault_latched)
  {
    drive.fault_latched = true;
    drive_stop();
    return;
  }
  /* Motor transactions may advance the clock; do not backdate feedback. */
  now_ms = HAL_GetTick();
  if (!drive.initialized ||
      ((now_ms - drive.last_poll_ms) < ROBOT_DRIVE_POLL_PERIOD_MS))
  {
    return;
  }

  wheel = (DriveWheel)drive.next_wheel;
  position_status = ZDT_WheelReadPosition(drive_zdt_wheels[wheel], &position,
                                          ROBOT_DRIVE_REPLY_TIMEOUT_MS);
  flags_status = ZDT_WheelReadStatusFlags(drive_zdt_wheels[wheel], &flags,
                                          ROBOT_DRIVE_REPLY_TIMEOUT_MS);
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  if (flags_status == HAL_OK &&
      (((flags & ZDT_STATUS_ENABLED) == 0U) ||
       ((flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT)) != 0U)))
    ChassisMotion_ReportWheelFault((uint8_t)wheel, CHASSIS_DETAIL_DRIVER_FLAGS, flags, HAL_ERROR);
  else if (position_status != HAL_OK)
    ChassisMotion_ReportWheelFault((uint8_t)wheel, CHASSIS_DETAIL_POSITION_IO, 0U, position_status);
  else if (flags_status != HAL_OK)
    ChassisMotion_ReportWheelFault((uint8_t)wheel, CHASSIS_DETAIL_STATUS_IO, 0U, flags_status);
#endif
  if ((position_status == HAL_OK) && (flags_status == HAL_OK))
  {
    now_ms = HAL_GetTick();
    uint32_t dt_ms = now_ms - drive.previous_tick[wheel];

    drive.feedback.pos_count[wheel] = position;
    drive.feedback.position_deg[wheel] =
        (float)position * ROBOT_MOTOR_POSITION_DEG_PER_LSB;
    if (drive.has_previous[wheel] && (dt_ms > 0U))
    {
      float delta_deg = (float)(position - drive.previous_units[wheel]) *
                        ROBOT_MOTOR_POSITION_DEG_PER_LSB *
                        drive_position_sign(wheel);
      drive.feedback.rpm[wheel] = delta_deg * (1000.0f / (float)dt_ms) /
                                  (6.0f * ROBOT_GEAR_RATIO);
    }
    drive.previous_units[wheel] = position;
    drive.previous_tick[wheel] = now_ms;
    drive.has_previous[wheel] = true;
    drive.feedback.last_update_ms[wheel] = now_ms;
    drive.feedback.online[wheel] = true;
    drive.feedback.fault[wheel] =
        ((flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT)) != 0U) ||
        ((flags & ZDT_STATUS_ENABLED) == 0U);
  }
  else
  {
    drive.feedback.online[wheel] = false;
    drive.feedback.fault[wheel] = true;
    drive.fault_latched = true;
  }

  if (!drive.has_origin)
  {
    bool all_sampled = true;
    for (index = 0U; index < DRIVE_WHEEL_COUNT; index++)
    {
      all_sampled = all_sampled && drive.has_previous[index];
    }
    if (all_sampled)
    {
      drive_reset_segment_origin();
    }
  }

  drive_update_distances();
  drive.next_wheel = (uint8_t)((drive.next_wheel + 1U) % DRIVE_WHEEL_COUNT);
  drive.last_poll_ms = now_ms;

  if (drive.feedback.fault[wheel])
  {
    drive.fault_latched = true;
  }
  if (!drive_is_healthy(HAL_GetTick()))
  {
    drive_stop();
  }
}

bool drive_is_healthy(uint32_t now_ms)
{
  uint8_t index;
  chassis_motion_status_t status;
  ChassisMotion_GetStatus(&status);

  if (!drive.initialized || drive.fault_latched || status.fault_latched)
  {
    return false;
  }
  for (index = 0U; index < DRIVE_WHEEL_COUNT; index++)
  {
    if (!drive.feedback.online[index] || drive.feedback.fault[index] ||
        ((now_ms - drive.feedback.last_update_ms[index]) >
         ROBOT_DRIVE_FEEDBACK_TIMEOUT_MS))
    {
      return false;
    }
  }
  return true;
}

void drive_set_wheel_rpm(float fl, float rl, float fr, float rr)
{
  if (!drive.initialized || drive.fault_latched)
  {
    return;
  }
  if (ChassisMotion_SubmitWheelRpm(drive_clamp_rpm(fl),
                                   drive_clamp_rpm(rl),
                                   drive_clamp_rpm(fr),
                                   drive_clamp_rpm(rr)) != HAL_OK)
  {
    drive.fault_latched = true;
    drive_stop();
  }
}

void drive_stop(void)
{
  ChassisMotion_RequestStop();
}

void drive_emergency_stop(void)
{
  ChassisMotion_RequestStop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

bool drive_is_stopped(void)
{
  chassis_motion_status_t status;
  ChassisMotion_GetStatus(&status);
  return status.stop_confirmed && !status.stop_pending &&
         !status.motion_pending && !status.fault_latched;
}

bool drive_read_feedback(DriveFeedback *fb)
{
  if (fb == NULL)
  {
    return false;
  }
  *fb = drive.feedback;
  return drive_is_healthy(HAL_GetTick());
}

void drive_reset_segment_origin(void)
{
  uint8_t index;

  for (index = 0U; index < DRIVE_WHEEL_COUNT; index++)
  {
    drive.origin_units[index] = drive.feedback.pos_count[index];
  }
  drive.has_origin = true;
  drive_update_distances();
}

float drive_get_segment_distance_mm(void)
{
  return drive.feedback.segment_distance_mm;
}
