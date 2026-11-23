#include "arm_circle_demo.h"
#include <stddef.h>
#include <string.h>

static ArmCircleStatus demo;
static int64_t taught_home[3], taught_front[3];
static uint32_t phase_tick, hold_tick;
static bool waiting;
static bool circle_started;
static int64_t Abs64(int64_t v) { return v < 0 ? -v : v; }
static int32_t ToCdeg(int64_t units)
{
  int64_t v = units * 36000LL;
  return (int32_t)(v < 0 ? -((-v + 32768LL) / 65536LL) :
      (v + 32768LL) / 65536LL);
}
static void Fail(uint8_t error, HAL_StatusTypeDef result)
{
  demo.error = error;
  demo.last_status = result == HAL_OK ? HAL_ERROR : result;
  demo.state = ARM_CIRCLE_FAULT;
  ArmAction1_Stop();
}
static bool ReadReleased(int64_t out[3])
{
  uint8_t axis, pass, flags;
  int64_t reading[3];
  for (pass = 0U; pass < 2U; pass++)
  {
    for (axis = 0U; axis < 3U; axis++)
    {
      demo.last_status = ZDT_ReadPosition(ZDT_BUS_ARM, (uint8_t)(axis + 1U),
          &reading[axis], ARM_READ_TIMEOUT_MS);
      if (demo.last_status == HAL_OK)
        demo.last_status = ZDT_ReadStatusFlags(ZDT_BUS_ARM,
            (uint8_t)(axis + 1U), &flags, ARM_READ_TIMEOUT_MS);
      if (demo.last_status != HAL_OK) return false;
      if (flags & (ZDT_STATUS_ENABLED | ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT))
      { demo.last_status = HAL_ERROR; return false; }
      if (pass != 0U && Abs64(reading[axis] - out[axis]) > ARM_ACTION1_TOL_UNITS)
      { demo.last_status = HAL_ERROR; return false; }
      out[axis] = reading[axis];
    }
    if (pass == 0U) HAL_Delay(20U);
  }
  return true;
}
static bool Target(unsigned index, int32_t out[3])
{
  unsigned i;
  if (!ArmCirclePath_Get(index, out)) return false;
  for (i = 0U; i < 3U; i++)
  {
    int64_t value = (int64_t)out[i] + demo.front_cdeg[i];
    /* Bound arithmetic and the explicitly taught demonstration travel.
     * This generous cap is NOT a measured mechanical limit. */
    if (value < -90000LL || value > 90000LL) return false;
    out[i] = (int32_t)value;
  }
  return true;
}
static bool Preflight(void)
{
  unsigned index;
  int32_t out[3];
  for (index = 0U; index < ARM_CIRCLE_PATH_COUNT; index++)
    if (!Target(index, out)) return false;
  return true;
}
static void Queue(void)
{
  int32_t offsets[3];
  if (!Target(demo.waypoint, offsets)) { Fail(3U, HAL_ERROR); return; }
  if (!ArmCircleMotion_Move(offsets)) { Fail(4U, HAL_ERROR); return; }
  waiting = false;
}
void ArmCircleDemo_Init(void)
{
  memset(&demo, 0, sizeof(demo));
  memset(taught_home, 0, sizeof(taught_home));
  memset(taught_front, 0, sizeof(taught_front));
  demo.state = ARM_CIRCLE_TEACH_HOME;
  waiting = false;
  circle_started = false;
  ArmCircleMotion_StreamCancel();
  ArmAction1_Init();
}
const ArmCircleStatus *ArmCircleDemo_GetStatus(void) { return &demo; }
void ArmCircleDemo_Press(void)
{
  unsigned i;
  int64_t actual[3];
  const ArmAction1Status *arm;
  switch (demo.state)
  {
    case ARM_CIRCLE_TEACH_HOME:
      if (!ReadReleased(taught_home)) { Fail(1U, demo.last_status); return; }
      demo.state = ARM_CIRCLE_TEACH_FRONT;
      break;
    case ARM_CIRCLE_TEACH_FRONT:
      if (!ReadReleased(taught_front)) { Fail(1U, demo.last_status); return; }
      for (i = 0U; i < 3U; i++)
      {
        if (Abs64(taught_front[i] - taught_home[i]) > 163840LL)
        { Fail(3U, HAL_ERROR); return; }
      }
      demo.state = ARM_CIRCLE_WAIT_START;
      break;
    case ARM_CIRCLE_WAIT_START:
      if (!ReadReleased(actual)) { Fail(1U, demo.last_status); return; }
      /* User manually returns approximately home. There is deliberately no
       * equality/tolerance comparison with the first teaching sample.
       * Keep only the broad travel/number bound, then capture the actual
       * current pose as this run's zero and rebase the saved front target. */
      for (i = 0U; i < 3U; i++)
        if (Abs64(taught_front[i] - actual[i]) > 163840LL)
        { Fail(3U, HAL_ERROR); return; }
      if (!ArmAction1_ConfirmZero()) { Fail(4U, HAL_ERROR); return; }
      arm = ArmAction1_GetStatus();
      for (i = 0U; i < 3U; i++)
        demo.front_cdeg[i] = ToCdeg(taught_front[i] - arm->base[i]);
      if (!Preflight()) { Fail(3U, HAL_ERROR); return; }
      demo.error = 0U; demo.last_status = HAL_OK;
      demo.state = ARM_CIRCLE_COUNTDOWN;
      demo.countdown_seconds = 5U;
      phase_tick = hold_tick = HAL_GetTick();
      break;
    case ARM_CIRCLE_COUNTDOWN:
    case ARM_CIRCLE_RUNNING:
    case ARM_CIRCLE_DONE:
      ArmAction1_Stop();
      demo.state = ArmAction1_GetStatus()->state == ARM_ACTION_FAULT ?
          ARM_CIRCLE_FAULT : ARM_CIRCLE_STOPPED;
      break;
    default: break;
  }
}
void ArmCircleDemo_Update(uint32_t now_ms)
{
  const ArmAction1Status *arm;
  uint32_t elapsed, dwell;
  if (demo.state < ARM_CIRCLE_COUNTDOWN || demo.state >= ARM_CIRCLE_STOPPED) return;
  if (ArmCircleMotion_StreamActive())
  {
    ArmCircleMotion_StreamUpdate(now_ms);
    demo.waypoint = 4U + (unsigned)(ArmCircleMotion_StreamProgress()*ARM_CIRCLE_SEGMENTS);
    arm = ArmAction1_GetStatus();
    if (arm->state == ARM_ACTION_FAULT || arm->state == ARM_ACTION_STOPPED)
      Fail(4U, arm->hal_status);
    return;
  }
  ArmAction1_Update(now_ms);
  arm = ArmAction1_GetStatus();
  if (arm->state == ARM_ACTION_FAULT || arm->state == ARM_ACTION_STOPPED)
  { Fail(4U, arm->hal_status); return; }
  if (arm->state != ARM_ACTION_MOVING && now_ms - hold_tick >= 250U)
  {
    if (!ArmAction1_VerifyHold()) { Fail(4U, HAL_ERROR); return; }
    hold_tick = HAL_GetTick();
  }
  if (demo.state == ARM_CIRCLE_COUNTDOWN)
  {
    elapsed = now_ms - phase_tick;
    if (elapsed < 5000U)
    { demo.countdown_seconds = (5000U - elapsed + 999U) / 1000U; return; }
    demo.state = ARM_CIRCLE_RUNNING;
    demo.countdown_seconds = 0U;
    demo.waypoint = 0U;
    Queue();
  }
  else if (demo.state == ARM_CIRCLE_RUNNING)
  {
    if (arm->state != ARM_ACTION_DONE) return;
    if (!waiting) { waiting = true; phase_tick = HAL_GetTick(); return; }
    dwell = demo.waypoint < 4U || demo.waypoint == ARM_CIRCLE_PATH_COUNT - 1U ?
        1000U : 80U;
    if (now_ms - phase_tick < dwell) return;
    if (demo.waypoint == 4U && !circle_started)
    {
      if (!ArmCircleMotion_StreamBegin(demo.front_cdeg))
      { Fail(4U, HAL_ERROR); return; }
      circle_started = true;
      waiting = false;
      return;
    }
    if (demo.waypoint + 1U == ARM_CIRCLE_PATH_COUNT)
    { demo.state = ARM_CIRCLE_DONE; return; }
    demo.waypoint++;
    Queue();
  }
}
