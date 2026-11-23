#include "vision_align.h"
#include <math.h>
#include <string.h>

static float clamp(float v, float limit)
{ return v > limit ? limit : (v < -limit ? -limit : v); }

static void halt(VisionAlign *a)
{
  (void)memset(&a->x, 0, sizeof(a->x));
  (void)memset(&a->y, 0, sizeof(a->y));
  (void)memset(a->wheel_rpm, 0, sizeof(a->wheel_rpm));
  a->stop = true;
}

bool VisionAlign_IsActive(const VisionAlign *a)
{
  return a->state == ALIGN_WAIT_QR || a->state == ALIGN_WAIT_VALID_XY ||
         a->state == ALIGN_ALIGNING || a->state == ALIGN_LOST_WAIT;
}

static bool valid_pid(const AlignPidConfig *p)
{
  return isfinite(p->kp) && isfinite(p->ki) && isfinite(p->kd) &&
    isfinite(p->integral_limit) && p->integral_limit >= 0.0f &&
    isfinite(p->derivative_tau_s) && p->derivative_tau_s >= 0.0f;
}

bool VisionAlign_Init(VisionAlign *a, const AlignConfig *config)
{
  float det;
  (void)memset(a, 0, sizeof(*a));
  a->result = 0xFFU; a->stop = true;
  if (config == 0) { VisionAlign_Fault(a, ALIGN_ERROR_CONFIG); return false; }
  a->config = *config;
  det = config->forward_dx*config->right_dy-config->forward_dy*config->right_dx;
  if (!valid_pid(&config->x) || !valid_pid(&config->y) ||
      !isfinite(config->forward_dx) || !isfinite(config->forward_dy) ||
      !isfinite(config->right_dx) || !isfinite(config->right_dy) ||
      !isfinite(det) || fabsf(det) < 0.01f ||
      !isfinite(config->max_wheel_rpm) || config->max_wheel_rpm <= 0.0f ||
      !isfinite(config->slew_rpm_s) || config->slew_rpm_s <= 0.0f ||
      !isfinite(config->deadband_px) || config->deadband_px < 0.0f ||
      config->xy_timeout_ms == 0U || config->task_timeout_ms < config->xy_timeout_ms ||
      config->task_timeout_ms > 0x7FFFFFFFU) {
    VisionAlign_Fault(a, ALIGN_ERROR_CONFIG); return false;
  }
  return true;
}

bool VisionAlign_Start(VisionAlign *a, uint32_t now)
{
  /* One shot per boot: an explicit Init is needed before a second run.
   * QR may be cached before PA0; old XY/results are never reused. */
  if (a->state != ALIGN_IDLE) return false;
  halt(a);
  a->state = a->qr_valid ? ALIGN_WAIT_VALID_XY : ALIGN_WAIT_QR;
  a->start_tick = now; a->command_tick = now;
  a->xy_valid = false; a->sample_pending = false;
  return true;
}

void VisionAlign_Stop(VisionAlign *a)
{
  halt(a); a->xy_valid = false; a->sample_pending = false;
  a->result_pending = false; a->state = ALIGN_STOPPED;
}

void VisionAlign_Fault(VisionAlign *a, AlignError error)
{
  halt(a); a->xy_valid = false; a->sample_pending = false;
  a->result_pending = false; a->error = error; a->state = ALIGN_FAULT;
}

void VisionAlign_OnEvent(VisionAlign *a, const VisionEvent *event)
{
  if (event->type == VISION_QR && (a->state == ALIGN_IDLE || VisionAlign_IsActive(a))) {
    /* Repeated QR burst cannot restart a task or overwrite its target. */
    if (!a->qr_valid) {
      (void)memcpy(a->qr, event->qr, sizeof(a->qr)); a->qr_valid = true;
      if (a->state == ALIGN_WAIT_QR) a->state = ALIGN_WAIT_VALID_XY;
    }
    return;
  }
  if (!VisionAlign_IsActive(a)) return;
  if (event->tick-a->start_tick >= 0x80000000U) return;
  if (event->tick-a->start_tick >= a->config.task_timeout_ms) {
    VisionAlign_Fault(a, ALIGN_ERROR_TIMEOUT); return;
  }
  if (event->type == VISION_POSITION && event->position <= 3U &&
      (event->position == 0U || a->qr_valid)) {
    halt(a); a->xy_valid = false; a->sample_pending = false;
    a->result = event->position; a->result_pending = true;
    a->state = a->result == 0U ? ALIGN_NO_TARGET : ALIGN_DONE;
    return;
  }
  if (event->type == VISION_LOST) {
    halt(a); a->xy_valid = false; a->sample_pending = false;
    a->stop_barrier = true;
    if (a->qr_valid) a->state = ALIGN_LOST_WAIT;
    return;
  }
  if (event->type == VISION_XY && a->qr_valid && event->want == a->qr[0]) {
    /* Timestamp belongs to RX, not to the time a backlog is consumed. */
    if (event->tick-a->start_tick >= 0x80000000U) return;
    if (a->xy_valid && event->tick == a->last_valid_xy_tick) return;
    a->dx = event->dx; a->dy = event->dy; a->size = event->size;
    a->last_valid_xy_tick = event->tick; a->xy_valid = true;
    a->sample_pending = true; a->state = ALIGN_ALIGNING;
  }
}

static float pid_step(AlignPid *p, const AlignPidConfig *config, float error,
                      float dt, float deadband, float limit)
{
  float candidate, out, raw_derivative;
  if (fabsf(error) <= deadband) { (void)memset(p, 0, sizeof(*p)); return 0.0f; }
  if (dt > 0.0f && p->initialized) {
    raw_derivative = (error-p->previous)/dt;
    p->derivative += dt/(config->derivative_tau_s+dt)*(raw_derivative-p->derivative);
  } else p->derivative = 0.0f;
  candidate = clamp(p->integral+config->ki*error*dt, config->integral_limit);
  out = config->kp*error+candidate+config->kd*p->derivative;
  /* Conditional integration: do not charge I further into output saturation. */
  if (fabsf(out) <= limit || out*error <= 0.0f) p->integral = candidate;
  p->previous = error; p->initialized = true;
  return clamp(config->kp*error+p->integral+config->kd*p->derivative, limit);
}

void VisionAlign_Update(VisionAlign *a, uint32_t now)
{
  float dt, command_dt, x, y, forward, right, peak = 0.0f, scale = 1.0f;
  float desired[4], delta[4], max_delta = 0.0f;
  uint8_t i;
  if (!VisionAlign_IsActive(a)) { halt(a); return; }
  if (now-a->start_tick >= a->config.task_timeout_ms) {
    VisionAlign_Fault(a, ALIGN_ERROR_TIMEOUT); return;
  }
  if (a->stop_barrier) {
    halt(a); a->stop_barrier = false; a->command_tick = now; return;
  }
  if (!a->xy_valid) { halt(a); a->command_tick = now; return; }
  if (now-a->last_valid_xy_tick >= a->config.xy_timeout_ms) {
    halt(a); a->xy_valid = false; a->sample_pending = false;
    a->state = ALIGN_LOST_WAIT; a->command_tick = now; return;
  }
  if (!a->sample_pending) return;
  a->sample_pending = false;
  dt = a->x.initialized || a->y.initialized ?
    (float)(a->last_valid_xy_tick-a->previous_sample_tick)*0.001f : 0.0f;
  a->previous_sample_tick = a->last_valid_xy_tick;
  x = pid_step(&a->x, &a->config.x, (float)a->dx, dt, a->config.deadband_px, a->config.max_wheel_rpm);
  y = pid_step(&a->y, &a->config.y, (float)a->dy, dt, a->config.deadband_px, a->config.max_wheel_rpm);
  forward = a->config.forward_dx*x+a->config.forward_dy*y;
  right = a->config.right_dx*x+a->config.right_dy*y;
  desired[0] = desired[3] = forward+right;
  desired[1] = desired[2] = forward-right;
  for (i = 0U; i < 4U; ++i) if (fabsf(desired[i]) > peak) peak = fabsf(desired[i]);
  if (peak > a->config.max_wheel_rpm) scale = a->config.max_wheel_rpm/peak;
  if (peak == 0.0f) {
    /* Inside camera tolerance stop immediately; only the final ASCII result
     * completes the task, never five locally counted zero samples. */
    (void)memset(a->wheel_rpm, 0, sizeof(a->wheel_rpm));
    a->stop = true; a->command_tick = now; return;
  }
  for (i = 0U; i < 4U; ++i) {
    delta[i] = desired[i]*scale-a->wheel_rpm[i];
    if (fabsf(delta[i]) > max_delta) max_delta = fabsf(delta[i]);
  }
  command_dt = (float)(now-a->command_tick)*0.001f;
  /* A long idle interval must not give the first command an unbounded jump. */
  if (command_dt > 0.10f) command_dt = 0.10f;
  scale = max_delta > a->config.slew_rpm_s*command_dt ?
    a->config.slew_rpm_s*command_dt/max_delta : 1.0f;
  for (i = 0U; i < 4U; ++i) a->wheel_rpm[i] += delta[i]*scale;
  a->command_tick = now; a->stop = false;
}

bool VisionAlign_TakeResult(VisionAlign *a, uint8_t *position)
{
  if (!a->result_pending || position == 0) return false;
  *position = a->result; a->result_pending = false; return true;
}
