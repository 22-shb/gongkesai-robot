#include "arc_control.h"
#include "arc_config.h"
#include "drivebase.h"
#include "imu.h"
#include "robot_config.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static struct {
  ArcStatus status;
  float angle, radius, rotation_radius, outer_rpm, max_forward;
  uint32_t started, updated, aligning, stable;
  bool waiting_stop;
  bool origin_ready;
} arc;

static float Clamp(float value, float low, float high)
{ return fminf(high, fmaxf(low, value)); }

static void StopOutput(void)
{
  arc.status.forward_rpm = arc.status.turn_rpm = 0.0f;
  drive_stop();
}
static void Fault(ArcFault fault)
{
  arc.status.state = ARC_STATE_FAULT;
  arc.status.fault = fault;
  StopOutput();
}
void arc_init(void) { (void)memset(&arc, 0, sizeof(arc)); }
void arc_stop(void)
{
  if (arc.status.state != ARC_STATE_FAULT) arc.status.state = ARC_STATE_IDLE;
  StopOutput();
}
void arc_get_status(ArcStatus *status)
{ if (status != NULL) *status = arc.status; }

bool arc_start_right(float angle_deg, float center_radius_mm,
                     float rotation_radius_mm, float outer_rpm,
                     float target_heading_deg, uint32_t now_ms)
{
  float radians;
  DriveFeedback fb;
  unsigned int i;
  if ((arc.status.state != ARC_STATE_IDLE && arc.status.state != ARC_STATE_DONE) ||
      !isfinite(angle_deg) || !isfinite(center_radius_mm) ||
      !isfinite(rotation_radius_mm) || !isfinite(outer_rpm) ||
      !isfinite(target_heading_deg) || angle_deg <= 0.0f || angle_deg > 180.0f ||
      rotation_radius_mm <= 0.0f || center_radius_mm <= rotation_radius_mm ||
      outer_rpm < ARC_CONFIG_MIN_FORWARD_RPM || outer_rpm > ROBOT_MAX_WHEEL_RPM ||
      !imu_is_valid_at(now_ms) || !drive_is_healthy(now_ms) || !drive_is_stopped())
    return false;
  arc_init();
  radians = angle_deg * 0.0174532925199433f;
  arc.angle = angle_deg;
  arc.radius = center_radius_mm;
  arc.rotation_radius = rotation_radius_mm;
  arc.outer_rpm = outer_rpm;
  arc.max_forward = outer_rpm * center_radius_mm /
                    (center_radius_mm + rotation_radius_mm);
  arc.status.target_heading_deg = target_heading_deg;
  arc.status.desired_heading_deg = target_heading_deg - angle_deg;
  arc.status.target_center_mm = radians * center_radius_mm;
  arc.status.target_left_mm = radians * (center_radius_mm + rotation_radius_mm);
  arc.status.target_right_mm = radians * (center_radius_mm - rotation_radius_mm);
  arc.started = arc.updated = now_ms;
  drive_reset_segment_origin();
  if (!drive_read_feedback(&fb)) return false;
  arc.origin_ready = true;
  for (i = 0; i < DRIVE_WHEEL_COUNT; i++)
    if ((int32_t)(fb.last_update_ms[i] - now_ms) < 0) arc.origin_ready = false;
  arc.status.state = ARC_STATE_RUNNING;
  return true;
}

void arc_update(uint32_t now_ms)
{
  DriveFeedback fb;
  unsigned int i;
  float rate, remaining, progress, forward, turn, dt, ideal_rate, peak;
  if (arc.status.state == ARC_STATE_IDLE || arc.status.state == ARC_STATE_DONE ||
      arc.status.state == ARC_STATE_FAULT) return;
  drive_update(now_ms);
  /* UART transactions advance the clock; health checks must not predate them. */
  now_ms = HAL_GetTick();
  if (!imu_is_valid_at(now_ms)) { Fault(ARC_FAULT_IMU); return; }
  if (!drive_is_healthy(now_ms) || !drive_read_feedback(&fb))
  { Fault(ARC_FAULT_DRIVE); return; }
  for (i = 0; i < DRIVE_WHEEL_COUNT; i++)
    if (!fb.online[i] || fb.fault[i] || !isfinite(fb.distance_mm[i]))
    { Fault(ARC_FAULT_DRIVE); return; }
  /* Position moves can finish between sequential wheel polls. Establish all
   * four origins from stopped samples taken after this arc's start, so prior
   * segment travel cannot leak into the new arc's distance. */
  if (!arc.origin_ready)
  {
    bool fresh = true;
    if (!drive_is_stopped()) { Fault(ARC_FAULT_DRIVE); return; }
    if ((uint32_t)(now_ms - arc.started) > ARC_CONFIG_TASK_TIMEOUT_MS)
    { Fault(ARC_FAULT_TIMEOUT); return; }
    for (i = 0; i < DRIVE_WHEEL_COUNT; i++)
      if ((int32_t)(fb.last_update_ms[i] - arc.started) < 0) fresh = false;
    if (fresh) { drive_reset_segment_origin(); arc.origin_ready = true; arc.updated = now_ms; }
    return;
  }
  arc.status.actual_left_mm = (fb.distance_mm[0] + fb.distance_mm[1]) * 0.5f;
  arc.status.actual_right_mm = (fb.distance_mm[2] + fb.distance_mm[3]) * 0.5f;
  arc.status.actual_center_mm = (arc.status.actual_left_mm + arc.status.actual_right_mm) * 0.5f;
  arc.status.current_heading_deg = -imu_get_yaw_deg();
  arc.status.heading_error_deg = angle_wrap_180(
      arc.status.target_heading_deg - arc.status.current_heading_deg);
  rate = -imu_get_gyro_z_dps();
  if (!isfinite(rate) || !isfinite(arc.status.current_heading_deg))
  { Fault(ARC_FAULT_IMU); return; }
  if ((uint32_t)(now_ms - arc.started) > ARC_CONFIG_TASK_TIMEOUT_MS)
  { Fault(ARC_FAULT_TIMEOUT); return; }
  remaining = arc.status.target_center_mm - arc.status.actual_center_mm;
  if (remaining < -ARC_CONFIG_DISTANCE_TOLERANCE_MM)
  { Fault(ARC_FAULT_DISTANCE); return; }
  dt = Clamp((float)(uint32_t)(now_ms - arc.updated) * 0.001f, 0.001f, 0.1f);
  arc.updated = now_ms;
  if (arc.status.state == ARC_STATE_RUNNING)
  {
    if (remaining <= ARC_CONFIG_DISTANCE_TOLERANCE_MM)
    {
      /* Latch the distance endpoint: never resume forward travel to fix yaw. */
      arc.status.state = ARC_STATE_ALIGNING;
      arc.aligning = now_ms;
      arc.waiting_stop = true;
      arc.status.desired_heading_deg = arc.status.target_heading_deg;
      StopOutput();
      return;
    }
    progress = Clamp(arc.status.actual_center_mm / arc.status.target_center_mm, 0.0f, 1.0f);
    arc.status.desired_heading_deg = arc.status.target_heading_deg - arc.angle + arc.angle * progress;
    forward = Clamp(arc.max_forward * remaining / ARC_CONFIG_DECEL_MM,
                    ARC_CONFIG_MIN_FORWARD_RPM, arc.max_forward);
    if (ROBOT_COMMAND_RAMP_ENABLED)
      forward = fminf(forward, arc.status.forward_rpm + ARC_CONFIG_ACCEL_RPM_PER_S * dt);
    ideal_rate = forward * (ROBOT_WHEEL_DIAMETER_MM * 3.14159265359f) /
                 (60.0f * arc.radius) * 57.295779513f;
    turn = -forward * arc.rotation_radius / arc.radius -
           ARC_CONFIG_HEADING_KP * angle_wrap_180(arc.status.desired_heading_deg - arc.status.current_heading_deg) +
           ARC_CONFIG_RATE_KD * (rate - ideal_rate);
    /* Both sides stay forward during the main arc; constrain the outer wheel. */
    turn = Clamp(turn, -0.8f * forward, 0.8f * forward);
    peak = forward + fabsf(turn);
    if (peak > arc.outer_rpm) { forward *= arc.outer_rpm / peak; turn *= arc.outer_rpm / peak; }
    arc.status.forward_rpm = forward;
    arc.status.turn_rpm = turn;
    drive_set_wheel_rpm(forward - turn, forward - turn, forward + turn, forward + turn);
    return;
  }
  if (fabsf(remaining) > ARC_CONFIG_DISTANCE_TOLERANCE_MM)
  { Fault(ARC_FAULT_DISTANCE); return; }
  if ((uint32_t)(now_ms - arc.aligning) > ARC_CONFIG_ALIGN_TIMEOUT_MS)
  { Fault(ARC_FAULT_TIMEOUT); return; }
  if (fabsf(arc.status.heading_error_deg) > ARC_CONFIG_MAX_ALIGN_ERROR_DEG)
  { Fault(ARC_FAULT_HEADING); return; }
  if (arc.waiting_stop)
  {
    if (!drive_is_stopped()) return;
    arc.waiting_stop = false;
  }
  if (fabsf(arc.status.heading_error_deg) > ARC_CONFIG_HEADING_TOLERANCE_DEG)
  {
    arc.status.state = ARC_STATE_ALIGNING;
    turn = -ARC_CONFIG_HEADING_KP * arc.status.heading_error_deg + ARC_CONFIG_RATE_KD * rate;
    turn = Clamp(turn, -ARC_CONFIG_ALIGN_MAX_RPM, ARC_CONFIG_ALIGN_MAX_RPM);
    if (fabsf(turn) < ARC_CONFIG_ALIGN_MIN_RPM)
      turn = (arc.status.heading_error_deg > 0.0f) ? -ARC_CONFIG_ALIGN_MIN_RPM : ARC_CONFIG_ALIGN_MIN_RPM;
    arc.status.turn_rpm = turn;
    drive_set_wheel_rpm(-turn, -turn, turn, turn);
    return;
  }
  if (arc.status.turn_rpm != 0.0f) StopOutput();
  if (!drive_is_stopped() || fabsf(rate) > ARC_CONFIG_STOP_RATE_DPS)
  { arc.status.state = ARC_STATE_ALIGNING; return; }
  if (arc.status.state != ARC_STATE_SETTLING)
  { arc.status.state = ARC_STATE_SETTLING; arc.stable = now_ms; }
  else if ((uint32_t)(now_ms - arc.stable) >= ARC_CONFIG_STABLE_MS)
    arc.status.state = ARC_STATE_DONE;
}
