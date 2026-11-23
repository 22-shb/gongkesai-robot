#include "turn_control.h"

#include "turn_config.h"
#include "robot_config.h"

#include <math.h>
#include <string.h>

typedef struct
{
  turn_status_t status;
  uint16_t max_wheel_rpm;
  int16_t previous_yaw_cdeg;
  uint32_t last_sample_tick;
  uint32_t task_started_tick;
  uint32_t last_control_tick;
  uint32_t stop_started_tick;
  uint8_t prepare_sample_count;
  uint8_t correction_attempts;
  bool has_sample;
  bool has_task_start;
} turn_context_t;

static turn_context_t turn;

static uint32_t Turn_Elapsed(uint32_t now_ms, uint32_t then_ms)
{
  return now_ms - then_ms;
}

static float Turn_Clamp(float value, float low, float high)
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

static int32_t Turn_WrapDeltaCdeg(int32_t delta_cdeg)
{
  while (delta_cdeg > 18000)
  {
    delta_cdeg -= 36000;
  }
  while (delta_cdeg <= -18000)
  {
    delta_cdeg += 36000;
  }
  return delta_cdeg;
}

static bool Turn_IsTerminal(void)
{
  return (turn.status.state == TURN_STATE_IDLE) ||
         (turn.status.state == TURN_STATE_DONE) ||
         (turn.status.state == TURN_STATE_FAULT);
}

static void Turn_EnterStopping(uint32_t now_ms)
{
  turn.status.state = TURN_STATE_STOPPING;
  turn.status.output_wheel_rpm = 0.0f;
  turn.status.stop_requested = true;
  turn.stop_started_tick = now_ms;
}

static void Turn_EnterFault(turn_fault_t fault, uint32_t now_ms)
{
  turn.status.fault = fault;
  turn.status.state = TURN_STATE_FAULT;
  turn.status.output_wheel_rpm = 0.0f;
  turn.status.stop_requested = true;
  turn.stop_started_tick = now_ms;
}

static void Turn_UpdateControlOutput(uint32_t now_ms)
{
  float target_rpm;
  float capped_rpm;
  float minimum_rpm;
  float output_limit;
  float maximum_change;
  float slew_rate;
  uint32_t elapsed_ms;

  target_rpm =
      TURN_CONFIG_KP_RPM_PER_DEG * turn.status.remaining_angle_deg -
      TURN_CONFIG_KD_RPM_PER_DPS * turn.status.yaw_rate_deg_per_sec;
  /* Damping may ask for a brief reverse command near the target.  Do not
   * reverse the turn direction; reduce the yaw command to zero and coast. */
  if ((target_rpm * turn.status.remaining_angle_deg) <= 0.0f)
  {
    target_rpm = 0.0f;
  }
  output_limit = turn.status.fine_correction ?
                 TURN_CONFIG_FINE_CORRECTION_MAX_RPM :
                 (float)turn.max_wheel_rpm;
  capped_rpm = Turn_Clamp(target_rpm, -output_limit, output_limit);
  minimum_rpm = (fabsf(turn.status.remaining_angle_deg) <=
                 TURN_CONFIG_FINE_ZONE_DEG) ?
                TURN_CONFIG_FINE_MIN_RPM : TURN_CONFIG_MIN_MOVING_RPM;
  if ((capped_rpm != 0.0f) && (fabsf(capped_rpm) < minimum_rpm))
  {
    capped_rpm = (capped_rpm < 0.0f) ? -minimum_rpm : minimum_rpm;
    capped_rpm = Turn_Clamp(capped_rpm, -output_limit, output_limit);
  }

  elapsed_ms = Turn_Elapsed(now_ms, turn.last_control_tick);
  slew_rate = (fabsf(capped_rpm) < fabsf(turn.status.output_wheel_rpm)) ?
              TURN_CONFIG_MAX_DECEL_RPM_PER_SEC :
              TURN_CONFIG_MAX_RPM_PER_SEC;
  maximum_change = slew_rate * ((float)elapsed_ms / 1000.0f);
  if (ROBOT_COMMAND_RAMP_ENABLED)
    turn.status.output_wheel_rpm += Turn_Clamp(
        capped_rpm - turn.status.output_wheel_rpm, -maximum_change,
        maximum_change);
  else
    turn.status.output_wheel_rpm = capped_rpm;
  turn.last_control_tick = now_ms;
}

void Turn_Init(void)
{
  (void)memset(&turn, 0, sizeof(turn));
  turn.status.state = TURN_STATE_IDLE;
}

HAL_StatusTypeDef Turn_StartRelative(float angle_deg, uint16_t max_wheel_rpm)
{
  if (!isfinite(angle_deg) || (fabsf(angle_deg) > TURN_CONFIG_MAX_REQUEST_DEG) ||
      (max_wheel_rpm == 0U) ||
      (max_wheel_rpm > TURN_CONFIG_MAX_WHEEL_RPM))
  {
    return HAL_ERROR;
  }
  if (!Turn_IsTerminal() || (turn.status.state == TURN_STATE_FAULT))
  {
    return HAL_BUSY;
  }

  Turn_Init();
  turn.status.requested_angle_deg = angle_deg;
  turn.status.remaining_angle_deg = angle_deg;
  turn.max_wheel_rpm = max_wheel_rpm;
  if (angle_deg == 0.0f)
  {
    turn.status.state = TURN_STATE_DONE;
    return HAL_OK;
  }

  turn.status.state = TURN_STATE_PREPARING;
  return HAL_OK;
}

void Turn_OnImuSample(int16_t yaw_cdeg, uint32_t sample_tick)
{
  int32_t delta_cdeg;
  uint32_t sample_gap_ms;
  float sample_rate;
  float previous_remaining_angle_deg;

  if (Turn_IsTerminal())
  {
    return;
  }

  turn.status.current_yaw_deg = TURN_CONFIG_IMU_YAW_SIGN *
                                ((float)yaw_cdeg / 100.0f);
  if (!turn.has_task_start)
  {
    turn.task_started_tick = sample_tick;
    turn.last_control_tick = sample_tick;
    turn.has_task_start = true;
  }

  if (!turn.has_sample)
  {
    turn.previous_yaw_cdeg = yaw_cdeg;
    turn.last_sample_tick = sample_tick;
    turn.has_sample = true;
    turn.prepare_sample_count = 1U;
    return;
  }

  sample_gap_ms = Turn_Elapsed(sample_tick, turn.last_sample_tick);
  if (sample_gap_ms > TURN_CONFIG_MAX_SAMPLE_GAP_MS)
  {
    Turn_EnterFault(TURN_FAULT_IMU_GAP, sample_tick);
    return;
  }

  delta_cdeg = Turn_WrapDeltaCdeg((int32_t)yaw_cdeg -
                                  (int32_t)turn.previous_yaw_cdeg);
  if ((delta_cdeg > TURN_CONFIG_MAX_SAMPLE_DELTA_CDEG) ||
      (delta_cdeg < -TURN_CONFIG_MAX_SAMPLE_DELTA_CDEG))
  {
    Turn_EnterFault(TURN_FAULT_IMU_JUMP, sample_tick);
    return;
  }

  turn.previous_yaw_cdeg = yaw_cdeg;
  turn.last_sample_tick = sample_tick;
  if (sample_gap_ms != 0U)
  {
    sample_rate = TURN_CONFIG_IMU_YAW_SIGN *
                  ((float)delta_cdeg * 10.0f / (float)sample_gap_ms);
    turn.status.yaw_rate_deg_per_sec =
        (turn.status.yaw_rate_deg_per_sec + sample_rate) * 0.5f;
  }

  if (turn.status.state == TURN_STATE_PREPARING)
  {
    turn.prepare_sample_count++;
    if (turn.prepare_sample_count >= TURN_CONFIG_PREPARE_STABLE_SAMPLES)
    {
      turn.status.state = TURN_STATE_TURNING;
    }
    return;
  }

  previous_remaining_angle_deg = turn.status.remaining_angle_deg;
  if ((turn.status.state == TURN_STATE_TURNING) ||
      (turn.status.state == TURN_STATE_STOPPING))
  {
    turn.status.turned_angle_deg += TURN_CONFIG_IMU_YAW_SIGN *
                                    ((float)delta_cdeg / 100.0f);
    turn.status.remaining_angle_deg = turn.status.requested_angle_deg -
                                      turn.status.turned_angle_deg;
  }

  if ((turn.status.state == TURN_STATE_TURNING) &&
      ((fabsf(turn.status.remaining_angle_deg) <=
        TURN_CONFIG_ANGLE_TOLERANCE_DEG) ||
       (!turn.status.fine_correction &&
        ((turn.status.requested_angle_deg *
          turn.status.remaining_angle_deg) < 0.0f)) ||
       (turn.status.fine_correction &&
        ((previous_remaining_angle_deg *
          turn.status.remaining_angle_deg) < 0.0f))))
  {
    Turn_EnterStopping(sample_tick);
  }
}

void Turn_Update(uint32_t now_ms)
{
  if (Turn_IsTerminal())
  {
    return;
  }

  if (!turn.has_task_start)
  {
    turn.task_started_tick = now_ms;
    turn.has_task_start = true;
  }
  if (turn.has_sample)
  {
    turn.status.imu_age_ms = Turn_Elapsed(now_ms, turn.last_sample_tick);
  }

  if (turn.status.state == TURN_STATE_PREPARING)
  {
    if (Turn_Elapsed(now_ms, turn.task_started_tick) >
        TURN_CONFIG_PREPARE_TIMEOUT_MS)
    {
      Turn_EnterFault(TURN_FAULT_PREPARE_TIMEOUT, now_ms);
    }
    return;
  }

  if (((turn.status.state == TURN_STATE_TURNING) ||
       (turn.status.state == TURN_STATE_STOPPING)) &&
      (turn.status.imu_age_ms > TURN_CONFIG_IMU_TIMEOUT_MS))
  {
    Turn_EnterFault(TURN_FAULT_IMU_TIMEOUT, now_ms);
    return;
  }
  if (((turn.status.state == TURN_STATE_TURNING) ||
       (turn.status.state == TURN_STATE_STOPPING)) &&
      (Turn_Elapsed(now_ms, turn.task_started_tick) > TURN_CONFIG_TASK_TIMEOUT_MS))
  {
    Turn_EnterFault(TURN_FAULT_TASK_TIMEOUT, now_ms);
    return;
  }
  if (turn.status.state == TURN_STATE_TURNING)
  {
    Turn_UpdateControlOutput(now_ms);
    return;
  }

  if ((turn.status.state == TURN_STATE_STOPPING) &&
      (Turn_Elapsed(now_ms, turn.stop_started_tick) >= TURN_CONFIG_STOP_STABLE_MS) &&
      (fabsf(turn.status.yaw_rate_deg_per_sec) <= TURN_CONFIG_STOP_RATE_DEG_PER_SEC))
  {
    if (fabsf(turn.status.remaining_angle_deg) <= TURN_CONFIG_ANGLE_TOLERANCE_DEG)
    {
      turn.status.state = TURN_STATE_DONE;
      turn.status.fault = TURN_FAULT_NONE;
      turn.status.stop_requested = true;
    }
    else if ((fabsf(turn.status.remaining_angle_deg) <=
              TURN_CONFIG_MAX_CORRECTION_ERROR_DEG) &&
             (turn.correction_attempts <
              TURN_CONFIG_MAX_CORRECTION_ATTEMPTS))
    {
      turn.correction_attempts++;
      turn.status.state = TURN_STATE_TURNING;
      turn.status.stop_requested = false;
      turn.status.fine_correction = true;
      turn.status.output_wheel_rpm = 0.0f;
      turn.last_control_tick = now_ms;
    }
    else
    {
      Turn_EnterFault(TURN_FAULT_FINAL_ERROR, now_ms);
    }
  }
}

void Turn_Stop(void)
{
  if (!Turn_IsTerminal())
  {
    turn.status.fault = TURN_FAULT_STOP_REQUESTED;
    Turn_EnterStopping(turn.has_sample ? turn.last_sample_tick : 0U);
  }
}

void Turn_OnMotionFault(uint32_t now_ms)
{
  if (!Turn_IsTerminal())
  {
    Turn_EnterFault(TURN_FAULT_MOTOR_COMMUNICATION, now_ms);
  }
}

void Turn_GetStatus(turn_status_t *status)
{
  if (status != NULL)
  {
    *status = turn.status;
  }
}
