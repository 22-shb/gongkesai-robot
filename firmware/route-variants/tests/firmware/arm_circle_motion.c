/* Generated isolated derivative of Core/Src/arm_action1.c.
 * Source SHA256: e4baa1b6c7699d77cd07c166c004f385b6bae02ad375712333118fed42b861f0
 * Regenerate with tests/firmware/create_arm_circle_project.py. */
#include "arm_circle_demo.h"
#include <string.h>

/* Taught MOTOR SHAFT offsets from the manually confirmed physical zero:
 * M1 base -140.00, M2 forearm -88.00, M3 shoulder +556.00 degrees.
 * Preserve M3's multi-turn travel; do not reduce modulo 360 degrees. */
static const int32_t taught_cdeg[ARM_MOTOR_COUNT] = {-14000, -8800, 55600};
static int32_t action_cdeg[ARM_MOTOR_COUNT];
static const uint16_t action_rpm[ARM_MOTOR_COUNT] = {
    6U, 6U, 6U};
static ArmAction1Status action;
static uint32_t phase_tick, poll_tick;
static uint32_t settle_tick;
static bool settle_active;
static uint8_t settle_samples;
static int64_t settle_position[ARM_MOTOR_COUNT], hold_tolerance;
static void MoveAll(void);

static int64_t Abs64(int64_t v) { return v < 0 ? -v : v; }
static int64_t RoundDivide(int64_t v, int64_t divisor)
{
  return (v < 0) ? -((-v + divisor / 2) / divisor) :
                    (v + divisor / 2) / divisor;
}

static HAL_StatusTypeDef StopAll(void)
{
  uint8_t i;
  HAL_StatusTypeDef result = HAL_OK, next;
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    next = ZDT_Stop(ZDT_BUS_ARM, (uint8_t)(i + 1U), ZDT_SYNC_NOW);
    if (result == HAL_OK && next != HAL_OK) { result = next; }
  }
  return result;
}

static void Fault(ArmAction1Fault reason, HAL_StatusTypeDef result, uint8_t axis)
{
  uint8_t i;
  action.fault_state = action.state;
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    action.fault_reference[i] = action.state == ARM_ACTION_MOVING ?
        action.target[i] : action.start[i];
  }
  action.fault = reason;
  action.hal_status = result;
  action.fault_axis = axis;
  action.state = ARM_ACTION_FAULT;
  action.stop_status = StopAll();
}

static bool ReadAll(void)
{
  uint8_t i;
  HAL_StatusTypeDef result;
  for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.feedback_status[i] = HAL_BUSY; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    result = ZDT_ReadPosition(ZDT_BUS_ARM, (uint8_t)(i + 1U),
                             &action.current[i], ARM_READ_TIMEOUT_MS);
    if (result == HAL_OK)
    {
      result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)(i + 1U),
                                  &action.flags[i], ARM_READ_TIMEOUT_MS);
    }
    action.feedback_status[i] = result;
    if (result != HAL_OK)
    {
      Fault(ARM_ACTION_FAULT_COMM, result, (uint8_t)(i + 1U));
      return false;
    }
    if (action.flags[i] & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT))
    {
      Fault(ARM_ACTION_FAULT_STALL, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
  }
  return true;
}

static bool CheckHold(void)
{
  uint8_t i;
  if (!ReadAll()) { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    if ((action.flags[i] & ZDT_STATUS_ENABLED) == 0U)
    {
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
    if (Abs64(action.current[i] - action.start[i]) > hold_tolerance)
    {
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
  }
  return true;
}

void ArmAction1_Init(void)
{
  uint8_t i;
  memset(&action, 0, sizeof(action));
  memcpy(action_cdeg, taught_cdeg, sizeof(action_cdeg));
  for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.feedback_status[i] = HAL_BUSY; }
  action.state = ARM_ACTION_WAIT_ZERO;
  hold_tolerance = ARM_ACTION1_TOL_UNITS;
  settle_active = false;
  phase_tick = poll_tick = HAL_GetTick();
}

const ArmAction1Status *ArmAction1_GetStatus(void) { return &action; }

bool ArmAction1_ConfirmZero(void)
{
  uint8_t i;
  int64_t previous[ARM_MOTOR_COUNT], pulses;
  HAL_StatusTypeDef result;
  if (action.state != ARM_ACTION_WAIT_ZERO) { return false; }
  if (!ReadAll()) { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    if (action.flags[i] & ZDT_STATUS_ENABLED)
    {
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
    previous[i] = action.current[i];
    action.start[i] = previous[i]; /* Diagnostic reference if alignment shifts. */
  }
  HAL_Delay(20U);
  if (!ReadAll()) { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    if ((action.flags[i] & ZDT_STATUS_ENABLED) ||
        Abs64(action.current[i] - previous[i]) > ARM_ACTION1_TOL_UNITS)
    {
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
    action.base[i] = action.current[i];
    action.start[i] = action.base[i];
    pulses = RoundDivide((int64_t)action_cdeg[i] * ZDT_EMM_PULSES_PER_REV, 36000LL);
    action.target[i] = action.base[i] +
        RoundDivide(pulses * 65536LL, ZDT_EMM_PULSES_PER_REV);
  }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    result = ZDT_Enable(ZDT_BUS_ARM, (uint8_t)(i + 1U), true, ZDT_SYNC_NOW);
    if (result != HAL_OK)
    {
      Fault(ARM_ACTION_FAULT_COMM, result, (uint8_t)(i + 1U));
      return false;
    }
  }
  HAL_Delay(20U);
  if (!CheckHold()) { return false; }
  action.zero_valid = 1U;
  action.state = ARM_ACTION_READY;
  poll_tick = HAL_GetTick();
  return true;
}

static bool CanStart(void)
{
  return (action.state == ARM_ACTION_READY || action.state == ARM_ACTION_DONE) &&
      action.zero_valid;
}

static void SelectTarget(bool target_is_action1)
{
  uint8_t i;
  int64_t pulses;
  action.target_is_action1 = target_is_action1 ? 1U : 0U;
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    pulses = RoundDivide((int64_t)action_cdeg[i] * ZDT_EMM_PULSES_PER_REV, 36000LL);
    action.target[i] = action.base[i] + (action.target_is_action1 ?
        RoundDivide(pulses * 65536LL, ZDT_EMM_PULSES_PER_REV) : 0LL);
  }
}

bool ArmAction1_SetActionOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{
  uint8_t i;
  int64_t pulses;
  if (offsets == NULL ||
      (action.state != ARM_ACTION_READY && action.state != ARM_ACTION_DONE) ||
      !action.zero_valid || action.at_action1 || !CheckHold())
  { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    action_cdeg[i] = offsets[i];
    pulses = RoundDivide((int64_t)action_cdeg[i] * ZDT_EMM_PULSES_PER_REV, 36000LL);
    action.target[i] = action.base[i] +
        RoundDivide(pulses * 65536LL, ZDT_EMM_PULSES_PER_REV);
  }
  return true;
}

bool ArmAction1_Start(void)
{
  if (!CanStart() || !CheckHold()) { return false; }
  SelectTarget(!action.at_action1);
  action.state = ARM_ACTION_COUNTDOWN;
  phase_tick = poll_tick = HAL_GetTick();
  action.countdown_seconds = ARM_ACTION1_COUNTDOWN_MS / 1000U;
  return true;
}

static bool ExecuteTarget(bool target_is_action1)
{
  if (!CanStart()) { return false; }
  if ((action.at_action1 != 0U) == target_is_action1) { return CheckHold(); }
  SelectTarget(target_is_action1);
  MoveAll(); /* Rechecks enabled holding before caching/triggering UART4. */
  return action.state == ARM_ACTION_MOVING || action.state == ARM_ACTION_DONE;
}

bool ArmAction1_Execute(void) { return ExecuteTarget(true); }
bool ArmAction1_Retract(void) { return ExecuteTarget(false); }
bool ArmAction1_VerifyHold(void) { return CanStart() && CheckHold(); }

void ArmAction1_Stop(void)
{
  ArmCircleMotion_StreamCancel();
  action.stop_status = StopAll();
  if (action.stop_status != HAL_OK && action.state != ARM_ACTION_FAULT)
  {
    action.fault_state = action.state;
    action.fault = ARM_ACTION_FAULT_COMM;
    action.hal_status = action.stop_status;
    action.state = ARM_ACTION_FAULT;
  }
  else if (action.state != ARM_ACTION_FAULT) { action.state = ARM_ACTION_STOPPED; }
}

static void MoveAll(void)
{
  uint8_t i;
  int64_t delta, pulses, longest = 0LL;
  uint16_t rpm;
  HAL_StatusTypeDef result;
  bool queued = false;
  if (!CheckHold()) { return; }
  /* The next envelope starts at sampled position, including an accepted
   * endpoint residual. Keep the manually confirmed base and fixed goal. */
  memcpy(action.start, action.current, sizeof(action.start));
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    delta = Abs64(action.target[i] - action.current[i]);
    if (delta > longest) longest = delta;
  }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    delta = action.target[i] - action.current[i];
    pulses = RoundDivide(delta * ZDT_EMM_PULSES_PER_REV, 65536LL);
    /* A zero-pulse command is not needed and its driver meaning is not
     * guaranteed. Leave that enabled axis holding its current position. */
    if (pulses == 0LL) { continue; }
    rpm = longest == 0LL ? 1U : (uint16_t)
        ((Abs64(delta) * action_rpm[i] + longest / 2LL) / longest);
    if (rpm == 0U) rpm = 1U;
    result = ZDT_MovePositionEmm(ZDT_BUS_ARM, (uint8_t)(i + 1U),
        pulses < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW, rpm, ARM_ACTION1_ACCEL_GRADE,
        (uint32_t)Abs64(pulses), ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE);
    if (result != HAL_OK)
    {
      Fault(ARM_ACTION_FAULT_COMM, result, (uint8_t)(i + 1U));
      return; /* Never trigger an incomplete cached group. */
    }
    queued = true;
  }
  if (!queued)
  {
    action.state = ARM_ACTION_DONE;
    action.at_action1 = action.target_is_action1;
    for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.start[i] = action.target[i]; }
    return;
  }
  result = ZDT_TriggerSync(ZDT_BUS_ARM);
  if (result != HAL_OK) { Fault(ARM_ACTION_FAULT_COMM, result, 0U); return; }
  action.state = ARM_ACTION_MOVING;
  settle_active = false;
  phase_tick = poll_tick = HAL_GetTick();
  action.countdown_seconds = 0U;
}

void ArmAction1_Update(uint32_t now_ms)
{
  uint8_t i;
  bool finished = true;
  int64_t delta, travel;
  uint32_t elapsed;
  if (action.state == ARM_ACTION_READY || action.state == ARM_ACTION_COUNTDOWN)
  {
    elapsed = now_ms - phase_tick;
    if (action.state == ARM_ACTION_COUNTDOWN && elapsed >= ARM_ACTION1_COUNTDOWN_MS)
    {
      MoveAll();
      return;
    }
    if (action.state == ARM_ACTION_COUNTDOWN)
    {
      action.countdown_seconds = (ARM_ACTION1_COUNTDOWN_MS - elapsed + 999U) / 1000U;
    }
    if (now_ms - poll_tick >= ARM_ACTION1_POLL_MS)
    {
      (void)CheckHold();
      poll_tick = HAL_GetTick();
    }
    return;
  }
  if (action.state != ARM_ACTION_MOVING) { return; }
  elapsed = now_ms - phase_tick;
  if (elapsed >= 45000U)
  {
    Fault(ARM_ACTION_FAULT_TIMEOUT, HAL_TIMEOUT, 0U);
    return;
  }
  if (elapsed < ARM_ACTION1_QUIET_MS || now_ms - poll_tick < ARM_ACTION1_POLL_MS)
  { return; }
  if (!ReadAll()) { return; }
  poll_tick = HAL_GetTick();
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    if ((action.flags[i] & ZDT_STATUS_ENABLED) == 0U)
    {
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i + 1U));
      return;
    }
    delta = action.target[i] - action.start[i];
    travel = action.current[i] - action.start[i];
    if (delta < 0) { travel = -travel; }
    if (travel < -ARM_ACTION1_TOL_UNITS ||
        travel > Abs64(delta) + ARM_ACTION1_OVERSHOOT_UNITS)
    {
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
      return;
    }
    if ((action.flags[i] & ZDT_STATUS_IN_POSITION) == 0U ||
        Abs64(action.current[i] - action.target[i]) > 54LL)
    { finished = false; }
  }
  if (!finished)
  {
    settle_active = false;
    return;
  }
  /* All axes must remain in range, report in-position and stay still across
   * fresh feedback samples. Never accept a single pass through the window. */
  if (settle_active)
  {
    for (i = 0U; i < ARM_MOTOR_COUNT; i++)
    {
      if (Abs64(action.current[i] - settle_position[i]) > ARM_ACTION1_STABLE_UNITS)
      { settle_active = false; break; }
    }
  }
  if (!settle_active)
  {
    memcpy(settle_position, action.current, sizeof(settle_position));
    settle_tick = HAL_GetTick();
    settle_active = true;
    settle_samples = 1U;
    return;
  }
  if (settle_samples < 3U) { settle_samples++; }
  if (settle_samples < 3U || HAL_GetTick() - settle_tick < ARM_ACTION1_SETTLE_MS)
  { return; }
  if (finished)
  {
    action.stop_status = StopAll();
    if (action.stop_status != HAL_OK)
    { Fault(ARM_ACTION_FAULT_COMM, action.stop_status, 0U); return; }
    action.state = ARM_ACTION_DONE;
    action.at_action1 = action.target_is_action1;
    hold_tolerance = 54LL;
    for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.start[i] = action.target[i]; }
  }
}

/* Consecutive waypoint API, isolated from the competition executor. Targets
 * always use the original ConfirmZero baseline, never the previous endpoint. */
bool ArmCircleMotion_Move(const int32_t offsets[3])
{
  uint8_t i;
  if (offsets == NULL || !CanStart() || !CheckHold()) return false;
  for (i = 0U; i < 3U; i++)
    if (offsets[i] < -90000 || offsets[i] > 90000) return false;
  memcpy(action_cdeg, offsets, sizeof(action_cdeg));
  SelectTarget(true);
  MoveAll();
  return action.state == ARM_ACTION_MOVING || action.state == ARM_ACTION_DONE;
}

#include "arm_circle_stream.inc"

