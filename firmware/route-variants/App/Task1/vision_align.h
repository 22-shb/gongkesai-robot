#ifndef VISION_ALIGN_H
#define VISION_ALIGN_H
#include "vision_protocol.h"

typedef enum {
  ALIGN_IDLE, ALIGN_WAIT_QR, ALIGN_WAIT_VALID_XY, ALIGN_ALIGNING, ALIGN_LOST_WAIT,
  ALIGN_DONE, ALIGN_NO_TARGET, ALIGN_FAULT, ALIGN_STOPPED
} AlignState;
typedef enum { ALIGN_ERROR_NONE, ALIGN_ERROR_CONFIG, ALIGN_ERROR_TIMEOUT,
  ALIGN_ERROR_UART, ALIGN_ERROR_OVERFLOW, ALIGN_ERROR_MOTOR, ALIGN_ERROR_NO_TARGET } AlignError;
typedef struct { float kp, ki, kd, integral_limit, derivative_tau_s; } AlignPidConfig;
typedef struct {
  AlignPidConfig x, y;
  /* Matrix maps the PID's signed dx/dy correction into forward/right rpm. */
  float forward_dx, forward_dy, right_dx, right_dy;
  float max_wheel_rpm, slew_rpm_s, deadband_px;
  uint32_t xy_timeout_ms, task_timeout_ms;
} AlignConfig;
typedef struct { float integral, previous, derivative; bool initialized; } AlignPid;
typedef struct {
  AlignConfig config;
  AlignState state;
  AlignError error;
  AlignPid x, y;
  uint8_t qr[3], result;
  bool qr_valid, stop, xy_valid, sample_pending, stop_barrier, result_pending;
  uint32_t start_tick, last_valid_xy_tick, previous_sample_tick, command_tick;
  int16_t dx, dy;
  uint16_t size;
  float wheel_rpm[4];
} VisionAlign;

bool VisionAlign_Init(VisionAlign *a, const AlignConfig *config);
bool VisionAlign_Start(VisionAlign *a, uint32_t now);
void VisionAlign_OnEvent(VisionAlign *a, const VisionEvent *event);
void VisionAlign_Update(VisionAlign *a, uint32_t now);
void VisionAlign_Stop(VisionAlign *a);
void VisionAlign_Fault(VisionAlign *a, AlignError error);
bool VisionAlign_TakeResult(VisionAlign *a, uint8_t *position);
bool VisionAlign_IsActive(const VisionAlign *a);
#endif
