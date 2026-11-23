#include "motion_control.h"

#include "drivebase.h"
#include "imu.h"
#include "robot_config.h"
#include "turn_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
  MotionStatus status;
  PID angle_pid;
  PID rate_pid;
  float max_rpm;
  float forward_unit, left_unit;
  bool vector_move;
  float tolerance;
  float decel_distance_mm;
  uint32_t started_ms;
  uint32_t last_update_ms;
  uint32_t settle_started_ms;
  uint32_t stable_started_ms;
  bool stable_active;
  uint8_t endpoint_corrections;
} motion_context_t;

static motion_context_t motion;

static float motion_clamp(float value, float low, float high)
{
  if (value < low)
  {
    return low;
  }
  if (value > high)
  {
    return high;
  }
  return value;
}

static float motion_pid_update(PID *pid, float error, float dt_s)
{
  float derivative = 0.0f;
  float output;

  if (dt_s <= 0.0f)
  {
    return motion_clamp(pid->kp * error, -pid->output_limit,
                        pid->output_limit);
  }
  pid->integral += error * dt_s;
  pid->integral = motion_clamp(pid->integral,
                               -ROBOT_HEADING_INTEGRAL_LIMIT,
                               ROBOT_HEADING_INTEGRAL_LIMIT);
  derivative = (error - pid->last_error) / dt_s;
  pid->last_error = error;
  output = (pid->kp * error) + (pid->ki * pid->integral) +
           (pid->kd * derivative);
  return motion_clamp(output, -pid->output_limit, pid->output_limit);
}

void heading_controller_reset(void)
{
  motion.angle_pid.kp = ROBOT_HEADING_OUTER_KP_DPS_PER_DEG;
  motion.angle_pid.ki = ROBOT_HEADING_OUTER_KI_DPS_PER_DEG_S;
  motion.angle_pid.kd = ROBOT_HEADING_OUTER_KD_DPS_S_PER_DEG;
  motion.angle_pid.integral = 0.0f;
  motion.angle_pid.last_error = 0.0f;
  motion.angle_pid.output_limit = ROBOT_HEADING_MAX_RATE_DPS;
  motion.rate_pid.kp = ROBOT_HEADING_RATE_KP_RPM_PER_DPS;
  motion.rate_pid.ki = ROBOT_HEADING_RATE_KI_RPM_PER_DEG;
  motion.rate_pid.kd = ROBOT_HEADING_RATE_KD_RPM_S_PER_DPS;
  motion.rate_pid.integral = 0.0f;
  motion.rate_pid.last_error = 0.0f;
  motion.rate_pid.output_limit = ROBOT_HEADING_MAX_CORRECTION_RPM;
}

float heading_controller_update(float target_yaw_deg, float yaw_deg,
                                float gyro_z_dps, float dt_s)
{
  float angle_error = shortest_angle_error(target_yaw_deg, yaw_deg);
  float target_rate = motion_pid_update(&motion.angle_pid, angle_error, dt_s);

  return motion_pid_update(&motion.rate_pid, target_rate - gyro_z_dps, dt_s);
}

void motion_init(void)
{
  (void)memset(&motion, 0, sizeof(motion));
  motion.forward_unit = 1.0f;
  motion.status.state = MOTION_STATE_IDLE;
  motion.status.result = MOTION_RESULT_IDLE;
  motion.tolerance = ROBOT_MOTION_DISTANCE_TOLERANCE_MM;
  motion.decel_distance_mm = ROBOT_MOTION_DECEL_DISTANCE_MM;
  heading_controller_reset();
}

static bool motion_can_start(void)
{
  return (motion.status.state == MOTION_STATE_IDLE) ||
         (motion.status.state == MOTION_STATE_DONE) ||
         (motion.status.state == MOTION_STATE_FAULT);
}

static MotionResult motion_start(MotionMode mode, float value,
                                 float target_yaw_deg, float max_rpm)
{
  uint32_t now_ms = HAL_GetTick();

  if (!isfinite(value) || !isfinite(target_yaw_deg) || !isfinite(max_rpm) ||
      (max_rpm <= 0.0f) || (max_rpm > ROBOT_MAX_WHEEL_RPM))
  {
    return MOTION_RESULT_INVALID_ARGUMENT;
  }
  if (!motion_can_start())
  {
    return MOTION_RESULT_BUSY;
  }
  if (!imu_is_valid_at(now_ms))
  {
    return MOTION_RESULT_IMU_FAULT;
  }
  if (!drive_is_healthy(now_ms))
  {
    return MOTION_RESULT_DRIVE_FAULT;
  }

  motion_init();
  motion.status.mode = mode;
  motion.tolerance = (mode == MOTION_MODE_TURN) ?
      ROBOT_MOTION_TURN_TOLERANCE_DEG : ROBOT_MOTION_DISTANCE_TOLERANCE_MM;
  motion.status.state = MOTION_STATE_RUNNING;
  motion.status.result = MOTION_RESULT_RUNNING;
  motion.status.target_distance_mm = (mode == MOTION_MODE_STRAIGHT) ? value : 0.0f;
  motion.status.target_yaw_deg = angle_wrap_180(target_yaw_deg);
  motion.max_rpm = max_rpm;
  motion.started_ms = now_ms;
  motion.last_update_ms = now_ms;
  drive_reset_segment_origin();
  return MOTION_RESULT_RUNNING;
}

MotionResult drive_straight_mm(float distance_mm, float target_yaw_deg,
                               float max_rpm)
{
  if (!isfinite(distance_mm) || !isfinite(target_yaw_deg) ||
      !isfinite(max_rpm) || (max_rpm <= 0.0f) ||
      (max_rpm > ROBOT_MAX_WHEEL_RPM))
  {
    return MOTION_RESULT_INVALID_ARGUMENT;
  }
  if (!motion_can_start())
  {
    return MOTION_RESULT_BUSY;
  }
  if (fabsf(distance_mm) <= ROBOT_MOTION_DISTANCE_TOLERANCE_MM)
  {
    drive_stop();
    motion_init();
    motion.status.state = MOTION_STATE_DONE;
    motion.status.result = MOTION_RESULT_DONE;
    return MOTION_RESULT_DONE;
  }
  return motion_start(MOTION_MODE_STRAIGHT, distance_mm, target_yaw_deg,
                      max_rpm);
}

MotionResult drive_vector_mm(float forward_mm, float left_mm, float target_yaw_deg, float max_rpm)
{
  float distance, scale;
  MotionResult result;
  if (!isfinite(forward_mm) || !isfinite(left_mm) || !isfinite(max_rpm) ||
      max_rpm <= 0.0f || max_rpm > ROBOT_MAX_WHEEL_RPM)
    return MOTION_RESULT_INVALID_ARGUMENT;
  distance = hypotf(forward_mm,left_mm);
  if (!isfinite(distance) || distance <= ROBOT_MOTION_DISTANCE_TOLERANCE_MM)
    return MOTION_RESULT_INVALID_ARGUMENT;
  scale = (fabsf(forward_mm)+fabsf(left_mm))/distance;
  result = motion_start(MOTION_MODE_STRAIGHT,distance,target_yaw_deg,max_rpm/scale);
  if (result == MOTION_RESULT_RUNNING)
  {
    motion.vector_move = true;
    motion.forward_unit = forward_mm/distance;
    motion.left_unit = left_mm/distance;
  }
  return result;
}

MotionResult turn_to_yaw(float target_yaw_deg, float max_rpm)
{
  if (!isfinite(target_yaw_deg))
  {
    return MOTION_RESULT_INVALID_ARGUMENT;
  }
  return motion_start(MOTION_MODE_TURN, 0.0f, target_yaw_deg, max_rpm);
}

MotionResult turn_relative(float delta_deg, float max_rpm)
{
  if (!isfinite(delta_deg) || (fabsf(delta_deg) > 180.0f))
  {
    return MOTION_RESULT_INVALID_ARGUMENT;
  }
  return turn_to_yaw(angle_wrap_180(imu_get_yaw_deg() + delta_deg), max_rpm);
}

void motion_configure_segment(float tolerance, float decel_distance_mm)
{
  if (isfinite(tolerance) && (tolerance > 0.0f))
  {
    motion.tolerance = tolerance;
  }
  if (isfinite(decel_distance_mm) && (decel_distance_mm > 0.0f))
  {
    motion.decel_distance_mm = decel_distance_mm;
  }
}

static void motion_enter_fault(MotionResult result)
{
  drive_stop();
  motion.status.base_rpm = 0.0f;
  motion.status.correction_rpm = 0.0f;
  motion.status.state = MOTION_STATE_FAULT;
  motion.status.result = result;
}

static void motion_enter_settling(uint32_t now_ms)
{
  drive_stop();
  motion.status.base_rpm = 0.0f;
  motion.status.correction_rpm = 0.0f;
  motion.status.state = MOTION_STATE_SETTLING;
  motion.settle_started_ms = now_ms;
}

static void motion_check_stable(bool in_window, uint32_t now_ms)
{
  if (!in_window)
  {
    motion.stable_active = false;
    return;
  }
  if (!motion.stable_active)
  {
    motion.stable_started_ms = now_ms;
    motion.stable_active = true;
  }
  else if ((now_ms - motion.stable_started_ms) >= ROBOT_MOTION_STABLE_TIME_MS)
  {
    motion_enter_settling(now_ms);
  }
}

static void motion_update_straight(float dt_s, uint32_t now_ms)
{
  float remaining = motion.status.target_distance_mm -
                    motion.status.actual_distance_mm;
  float direction = (motion.status.target_distance_mm >= 0.0f) ? 1.0f : -1.0f;
  float desired_rpm = motion.max_rpm;
  float max_delta = ROBOT_MOTION_ACCEL_RPM_PER_S * dt_s;
  float correction_limit;
  float speed_mm_per_s = motion.max_rpm *
      (3.14159265f * ROBOT_WHEEL_DIAMETER_MM) / (60.0f * ROBOT_GEAR_RATIO);
  /* A linear remaining-distance speed profile needs D >= v*v/a to stay
   * within its own slew limit at the start of braking. Add transport and
   * feedback margin; a fixed 150 mm profile is too short at 100 RPM. */
  float braking_distance_mm = speed_mm_per_s *
      (motion.max_rpm / ROBOT_MOTION_ACCEL_RPM_PER_S +
       (float)ROBOT_MOTION_BRAKE_MARGIN_MS / 1000.0f);
  float decel_distance_mm = fmaxf(motion.decel_distance_mm, braking_distance_mm);

  if ((direction * remaining) < -motion.tolerance)
  {
    motion_enter_fault(MOTION_RESULT_OVERSHOOT);
    return;
  }

  if (fabsf(remaining) < decel_distance_mm)
  {
    desired_rpm *= fabsf(remaining) / decel_distance_mm;
  }
  desired_rpm = motion_clamp(desired_rpm,
                             fminf(ROBOT_MOTION_MIN_RPM, motion.max_rpm),
                             motion.max_rpm) * direction;
  if (ROBOT_COMMAND_RAMP_ENABLED)
    motion.status.base_rpm += motion_clamp(
        desired_rpm - motion.status.base_rpm, -max_delta, max_delta);
  else
    motion.status.base_rpm = desired_rpm;
  motion.status.correction_rpm = heading_controller_update(
      motion.status.target_yaw_deg, motion.status.current_yaw_deg,
      motion.status.gyro_z_dps, dt_s);
  correction_limit = 0.8f * fabsf(motion.status.base_rpm);
  if (fabsf(remaining) <= motion.tolerance)
  {
    /* Hold distance while aligning heading; do not crawl out of the window. */
    motion.status.base_rpm = 0.0f;
    correction_limit = fminf(motion.max_rpm,
                             ROBOT_HEADING_MAX_CORRECTION_RPM);
    if (fabsf(motion.status.yaw_error_deg) <=
        ROBOT_MOTION_HEADING_TOLERANCE_DEG)
    {
      motion.status.correction_rpm = 0.0f;
    }
  }
  if ((fabsf(motion.status.yaw_error_deg) >
       ROBOT_MOTION_HEADING_TOLERANCE_DEG) &&
      (fabsf(motion.status.gyro_z_dps) <= ROBOT_HEADING_FINE_RATE_DPS) &&
      ((motion.status.correction_rpm * motion.status.yaw_error_deg) > 0.0f) &&
      (fabsf(motion.status.correction_rpm) < ROBOT_HEADING_MIN_CORRECTION_RPM))
  {
    /* Preserve the PID direction and damping. Only raise a low-rate,
     * correctly directed correction above the integer-RPM dead zone. */
    motion.status.correction_rpm = (motion.status.yaw_error_deg < 0.0f) ?
        -ROBOT_HEADING_MIN_CORRECTION_RPM : ROBOT_HEADING_MIN_CORRECTION_RPM;
  }
  motion.status.correction_rpm = motion_clamp(motion.status.correction_rpm,
                                              -correction_limit,
                                              correction_limit);
  {
    float base = motion.status.base_rpm;
    float scale = fabsf(motion.forward_unit)+fabsf(motion.left_unit);
    float available = (ROBOT_MAX_WHEEL_RPM-fabsf(motion.status.correction_rpm))/scale;
    float forward, left;
    if (motion.vector_move) base = motion_clamp(base,-available,available);
    forward = base*motion.forward_unit;
    left = base*motion.left_unit;
    drive_set_wheel_rpm(forward-left-motion.status.correction_rpm,
                        forward+left-motion.status.correction_rpm,
                        forward+left+motion.status.correction_rpm,
                        forward-left+motion.status.correction_rpm);
  }

  motion_check_stable((fabsf(remaining) <= motion.tolerance) &&
      (fabsf(motion.status.yaw_error_deg) <=
       ROBOT_MOTION_HEADING_TOLERANCE_DEG) &&
      (fabsf(motion.status.gyro_z_dps) <= ROBOT_HEADING_FINE_RATE_DPS), now_ms);
}

static void motion_update_turn(float dt_s, uint32_t now_ms)
{
  float rpm = heading_controller_update(motion.status.target_yaw_deg,
                                        motion.status.current_yaw_deg,
                                        motion.status.gyro_z_dps, dt_s);

  rpm = motion_clamp(rpm, -motion.max_rpm, motion.max_rpm);
  if ((fabsf(motion.status.yaw_error_deg) > motion.tolerance) &&
      (fabsf(rpm) < ROBOT_MOTION_MIN_RPM))
  {
    rpm = (motion.status.yaw_error_deg < 0.0f) ?
          -fminf(ROBOT_MOTION_MIN_RPM, motion.max_rpm) :
           fminf(ROBOT_MOTION_MIN_RPM, motion.max_rpm);
  }
  if ((fabsf(motion.status.yaw_error_deg) <= motion.tolerance) &&
      (fabsf(motion.status.gyro_z_dps) <= 5.0f))
  {
    rpm = 0.0f;
  }
  motion.status.correction_rpm = rpm;
  drive_set_wheel_rpm(-rpm, -rpm, rpm, rpm);

  motion_check_stable((fabsf(motion.status.yaw_error_deg) <= motion.tolerance) &&
      (fabsf(motion.status.gyro_z_dps) <= 5.0f), now_ms);
}

static void motion_update_endpoint(float dt_s, uint32_t now_ms)
{
  float rpm;
  float limit = fminf(motion.max_rpm, TURN_CONFIG_FINE_CORRECTION_MAX_RPM);
  /* Keep the original segment origin. Never restart distance motion after
   * the endpoint was accepted; translation during correction is a fault. */
  if ((fabsf(motion.status.target_distance_mm - motion.status.actual_distance_mm) >
       motion.tolerance) ||
      (fabsf(motion.status.yaw_error_deg) > TURN_CONFIG_MAX_CORRECTION_ERROR_DEG))
  {
    motion_enter_fault(MOTION_RESULT_FINAL_ERROR);
    return;
  }
  rpm = heading_controller_update(motion.status.target_yaw_deg,
      motion.status.current_yaw_deg, motion.status.gyro_z_dps, dt_s);
  if (fabsf(motion.status.yaw_error_deg) <= ROBOT_MOTION_HEADING_TOLERANCE_DEG)
    rpm = 0.0f;
  else if ((fabsf(motion.status.gyro_z_dps) <= ROBOT_HEADING_FINE_RATE_DPS) &&
           (rpm * motion.status.yaw_error_deg > 0.0f) &&
           (fabsf(rpm) < ROBOT_HEADING_MIN_CORRECTION_RPM))
    rpm = (motion.status.yaw_error_deg < 0.0f) ?
          -ROBOT_HEADING_MIN_CORRECTION_RPM : ROBOT_HEADING_MIN_CORRECTION_RPM;
  rpm = motion_clamp(rpm, -limit, limit);
  motion.status.base_rpm = 0.0f;
  motion.status.correction_rpm = rpm;
  drive_set_wheel_rpm(-rpm, -rpm, rpm, rpm);
  motion_check_stable(
      (fabsf(motion.status.yaw_error_deg) <= ROBOT_MOTION_HEADING_TOLERANCE_DEG) &&
      (fabsf(motion.status.gyro_z_dps) <= ROBOT_HEADING_FINE_RATE_DPS), now_ms);
}

void motion_update(uint32_t now_ms)
{
  float dt_s;

  drive_update(now_ms);
  now_ms = HAL_GetTick();
  if ((motion.status.state == MOTION_STATE_IDLE) ||
      (motion.status.state == MOTION_STATE_DONE) ||
      (motion.status.state == MOTION_STATE_FAULT))
  {
    return;
  }
  motion.status.elapsed_ms = now_ms - motion.started_ms;
  if (!imu_is_valid_at(now_ms))
  {
    motion_enter_fault(MOTION_RESULT_IMU_FAULT);
    return;
  }
  if (!drive_is_healthy(now_ms))
  {
    motion_enter_fault(MOTION_RESULT_DRIVE_FAULT);
    return;
  }
  if (motion.status.elapsed_ms > ROBOT_MOTION_TASK_TIMEOUT_MS)
  {
    motion_enter_fault(MOTION_RESULT_TIMEOUT);
    return;
  }

  motion.status.current_yaw_deg = imu_get_yaw_deg();
  motion.status.yaw_error_deg = shortest_angle_error(
      motion.status.target_yaw_deg, motion.status.current_yaw_deg);
  motion.status.gyro_z_dps = imu_get_gyro_z_dps();
  motion.status.actual_distance_mm = drive_get_segment_distance_mm();
  if (motion.vector_move)
  {
    DriveFeedback fb;
    float forward, left;
    if (!drive_read_feedback(&fb))
    { motion_enter_fault(MOTION_RESULT_DRIVE_FAULT); return; }
    forward = 0.25f*(fb.distance_mm[0]+fb.distance_mm[1]+fb.distance_mm[2]+fb.distance_mm[3]);
    left = 0.25f*(-fb.distance_mm[0]+fb.distance_mm[1]+fb.distance_mm[2]-fb.distance_mm[3]);
    motion.status.actual_distance_mm = forward*motion.forward_unit+left*motion.left_unit;
  }

  if (motion.status.state == MOTION_STATE_SETTLING)
  {
    if ((now_ms - motion.settle_started_ms) >= ROBOT_MOTION_SETTLE_MS)
    {
      float yaw_tolerance = (motion.status.mode == MOTION_MODE_TURN) ?
          motion.tolerance : ROBOT_MOTION_HEADING_TOLERANCE_DEG;
      if ((motion.status.mode == MOTION_MODE_STRAIGHT) &&
           (fabsf(motion.status.target_distance_mm -
                  motion.status.actual_distance_mm) > motion.tolerance))
      {
        motion_enter_fault(MOTION_RESULT_FINAL_ERROR);
      }
      else if (fabsf(motion.status.yaw_error_deg) > yaw_tolerance)
      {
        if ((motion.status.mode != MOTION_MODE_STRAIGHT) ||
            (fabsf(motion.status.yaw_error_deg) > TURN_CONFIG_MAX_CORRECTION_ERROR_DEG) ||
            (motion.endpoint_corrections >= TURN_CONFIG_MAX_CORRECTION_ATTEMPTS))
          motion_enter_fault(MOTION_RESULT_FINAL_ERROR);
        else if (drive_is_stopped() &&
                 (fabsf(motion.status.gyro_z_dps) <= ROBOT_HEADING_FINE_RATE_DPS))
        {
          motion.endpoint_corrections++;
          motion.status.state = MOTION_STATE_ALIGNING;
          motion.stable_active = false;
          motion.last_update_ms = now_ms;
          heading_controller_reset();
        }
      }
      else if (drive_is_stopped() &&
               (fabsf(motion.status.gyro_z_dps) <=
                ((motion.status.mode == MOTION_MODE_STRAIGHT) ?
                 ROBOT_HEADING_FINE_RATE_DPS : 5.0f)))
      {
        motion.status.state = MOTION_STATE_DONE;
        motion.status.result = MOTION_RESULT_DONE;
      }
    }
    return;
  }

  dt_s = (float)(now_ms - motion.last_update_ms) / 1000.0f;
  if (dt_s <= 0.0f)
  {
    return;
  }
  motion.last_update_ms = now_ms;
  if (dt_s > 0.25f)
  {
    dt_s = 0.25f;
  }
  if (motion.status.state == MOTION_STATE_ALIGNING)
  {
    motion_update_endpoint(dt_s, now_ms);
  }
  else if (motion.status.mode == MOTION_MODE_STRAIGHT)
  {
    motion_update_straight(dt_s, now_ms);
  }
  else if (motion.status.mode == MOTION_MODE_TURN)
  {
    motion_update_turn(dt_s, now_ms);
  }
}

void motion_stop(void)
{
  drive_stop();
  motion.status.base_rpm = 0.0f;
  motion.status.correction_rpm = 0.0f;
  motion.status.state = MOTION_STATE_IDLE;
  motion.status.result = MOTION_RESULT_IDLE;
}

void motion_get_status(MotionStatus *status)
{
  if (status != NULL)
  {
    *status = motion.status;
  }
}
