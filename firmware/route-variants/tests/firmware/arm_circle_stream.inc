/* Finite-horizon position streaming. If updates cease, each driver still has
 * a bounded position endpoint; no unbounded speed command is used. */
#include <math.h>
static bool stream_active;
static uint32_t stream_start, stream_tick;
static int32_t stream_front[3];
static float stream_progress;
#define CIRCLE_STREAM_TIME_MS (60000U)
#define CIRCLE_STREAM_PERIOD_MS (100U)
#define CIRCLE_STREAM_AHEAD_MS (250U)

void ArmCircleMotion_StreamCancel(void) { stream_active = false; }
bool ArmCircleMotion_StreamActive(void) { return stream_active; }
float ArmCircleMotion_StreamProgress(void) { return stream_progress; }
static float CirclePhase(uint32_t elapsed)
{
  float u = elapsed >= CIRCLE_STREAM_TIME_MS ? 1.0f :
      (float)elapsed / (float)CIRCLE_STREAM_TIME_MS;
  /* Quintic start/end: zero angular speed and acceleration at closure. */
  float p = u*u*u*(10.0f + u*(-15.0f + 6.0f*u));
  return p < 0.0f ? 0.0f : (p > 1.0f ? 1.0f : p);
}
bool ArmCircleMotion_StreamBegin(const int32_t front[3])
{
  if (front == NULL || !CanStart() || !CheckHold()) return false;
  memcpy(stream_front, front, sizeof(stream_front));
  stream_start = stream_tick = HAL_GetTick();
  stream_progress = 0.0f;
  action.state = ARM_ACTION_MOVING;
  stream_active = true;
  return true;
}
void ArmCircleMotion_StreamUpdate(uint32_t now_ms)
{
  float reference[3], ahead[3];
  uint32_t elapsed;
  uint8_t i;
  int64_t desired, endpoint, delta, pulses;
  int32_t close_target[3];
  uint16_t rpm;
  HAL_StatusTypeDef result;
  bool queued = false;
  if (!stream_active || now_ms - stream_tick < CIRCLE_STREAM_PERIOD_MS) return;
  if (now_ms - stream_tick > 500U)
  {
    stream_active = false;
    Fault(ARM_ACTION_FAULT_TIMEOUT, HAL_TIMEOUT, 0U); return;
  }
  if (!ReadAll()) { stream_active = false; return; }
  now_ms = HAL_GetTick();
  elapsed = now_ms - stream_start;
  stream_progress = CirclePhase(elapsed);
  if (!ArmCirclePath_Phase(6.28318530718f*stream_progress, reference) ||
      !ArmCirclePath_Phase(6.28318530718f*CirclePhase(elapsed + CIRCLE_STREAM_AHEAD_MS), ahead))
  {
    stream_active = false;
    Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, 0U); return;
  }
  for (i = 0; i < 3; i++)
  {
    if (!(action.flags[i] & ZDT_STATUS_ENABLED))
    {
      stream_active = false;
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i+1U)); return;
    }
    desired = action.base[i] + (int64_t)
        (((float)stream_front[i]/100.0f + reference[i])*65536.0f/360.0f);
    /* 8 motor degrees tracking envelope (~1.78 output degrees), distinct
     * from the tight final holding window. Not a mechanical limit. */
    if (Abs64(desired - action.current[i]) > 1457LL)
    {
      stream_active = false;
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i+1U)); return;
    }
  }
  if (elapsed >= CIRCLE_STREAM_TIME_MS)
  {
    stream_active = false;
    result = StopAll();
    if (result != HAL_OK) { Fault(ARM_ACTION_FAULT_COMM, result, 0U); return; }
    /* One final precise closure, using normal position/settling checks. */
    action.state = ARM_ACTION_DONE;
    memcpy(action.start, action.current, sizeof(action.start));
    if (!ArmCirclePath_Get(4U, close_target))
    { Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, 0U); return; }
    for (i = 0; i < 3; i++) close_target[i] += stream_front[i];
    if (!ArmCircleMotion_Move(close_target) && action.state != ARM_ACTION_FAULT)
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, 0U);
    return;
  }
  for (i = 0; i < 3; i++)
  {
    endpoint = action.base[i] + (int64_t)
        (((float)stream_front[i]/100.0f + ahead[i])*65536.0f/360.0f);
    delta = endpoint - action.current[i];
    pulses = RoundDivide(delta * ZDT_EMM_PULSES_PER_REV, 65536LL);
    action.target[i] = endpoint;
    if (pulses == 0) continue;
    rpm = (uint16_t)((Abs64(delta)*60000LL + 8192000LL)/16384000LL);
    if (rpm < 1U) rpm = 1U;
    if (rpm > 6U) rpm = 6U;
    /* Grade 0: no per-packet ramp. The quintic time law ramps the path.
     * Reissue a finite endpoint ahead of the current reference, before the
     * prior endpoint. Driver retarget behaviour still needs bench checking. */
    result = ZDT_MovePositionEmm(ZDT_BUS_ARM, (uint8_t)(i+1U),
        pulses < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW, rpm, 0U,
        (uint32_t)Abs64(pulses), ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE);
    if (result != HAL_OK)
    {
      stream_active = false;
      Fault(ARM_ACTION_FAULT_COMM, result, (uint8_t)(i+1U)); return;
    }
    queued = true;
  }
  if (queued)
  {
    result = ZDT_TriggerSync(ZDT_BUS_ARM);
    if (result != HAL_OK)
    {
      stream_active = false;
      Fault(ARM_ACTION_FAULT_COMM, result, 0U); return;
    }
  }
  stream_tick = HAL_GetTick();
}
