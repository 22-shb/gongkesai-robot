#include "arm_action1.h"
#include <string.h>

/* Taught MOTOR SHAFT offsets from the manually confirmed physical zero:
 * M1 base -140.00, M2 forearm -88.00, M3 shoulder +556.00 degrees.
 * Preserve M3's multi-turn travel; do not reduce modulo 360 degrees. */
static const int32_t taught_cdeg[ARM_MOTOR_COUNT] = {-14000, -8800, 55600};
static int32_t action_cdeg[ARM_MOTOR_COUNT];
static const uint16_t action_rpm[ARM_MOTOR_COUNT] = {
    ARM_ACTION1_BASE_RPM, ARM_ACTION1_ELBOW_RPM, ARM_ACTION1_SHOULDER_RPM};
static const uint16_t original_rpm[ARM_MOTOR_COUNT] = {18U, 18U, ARM_ACTION1_SHOULDER_RPM};
static ArmAction1Status action;
static uint32_t phase_tick, poll_tick;
static uint32_t settle_tick;
static bool settle_active;
static uint8_t settle_samples;
static uint32_t shoulder_delay_ms;
static bool shoulder_pending;
static bool elbow_pending;
static bool opening_retract;
/* Small M3 deflection at the folded end during the opening route (~6 shaft degrees). */
static const int64_t opening_fold_tolerance = 1092LL;
/* 65 joint degrees at 4.5:1 = 292.5 shaft degrees = 53248 encoder units. */
static const int64_t shoulder_clearance_units = 53248LL;
static bool coordinated;
static bool drop_pair;
static bool custom_move;
static bool travel_hold_deviation;
static uint16_t coordinated_limits[ARM_MOTOR_COUNT];
static int64_t settle_position[ARM_MOTOR_COUNT], hold_tolerance;
static void MoveAll(bool shoulder_first, bool opening_return);

static int64_t Abs64(int64_t v) { return v < 0 ? -v : v; }
static int64_t PositionTolerance(uint8_t axis, int64_t nominal)
{ return opening_retract && axis == 2U ? opening_fold_tolerance : nominal; }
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
  shoulder_pending=false;
  elbow_pending=false;
  action.stop_status = StopAll();
}

static HAL_StatusTypeDef ReadAxis(uint8_t i)
{
  HAL_StatusTypeDef result = ZDT_ReadPosition(ZDT_BUS_ARM, (uint8_t)(i + 1U),
                                              &action.current[i], ARM_READ_TIMEOUT_MS);
  if (result == HAL_OK)
    result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)(i + 1U),
                                 &action.flags[i], ARM_READ_TIMEOUT_MS);
  return result;
}

static bool ReadAllWithRetry(bool retry)
{
  uint8_t i;
  HAL_StatusTypeDef result;
  for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.feedback_status[i] = HAL_BUSY; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    result = ReadAxis(i);
    if (result != HAL_OK && retry)
    {
      retry = false;
      result = ReadAxis(i);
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

static bool ReadAll(void) { return ReadAllWithRetry(false); }

static bool CheckHoldMode(bool travelling, bool allow_pose_deviation)
{
  uint8_t i;
  bool deviation = false;
  if (!ReadAllWithRetry(travelling)) { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    int64_t error = Abs64(action.current[i] - action.start[i]);
    if ((action.flags[i] & ZDT_STATUS_ENABLED) == 0U)
    {
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i + 1U));
      return false;
    }
    if (!allow_pose_deviation && error > PositionTolerance(i, hold_tolerance))
    {
      if (!travelling || travel_hold_deviation || error > ARM_ACTION1_OVERSHOOT_UNITS)
      {
        Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
        return false;
      }
      deviation = true;
    }
  }
  travel_hold_deviation = deviation;
  return true;
}

static bool CheckHold(void) { return CheckHoldMode(false, false); }

void ArmAction1_Init(void)
{
  uint8_t i;
  memset(&action, 0, sizeof(action));
  memcpy(action_cdeg, taught_cdeg, sizeof(action_cdeg));
  for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.feedback_status[i] = HAL_BUSY; }
  action.state = ARM_ACTION_WAIT_ZERO;
  hold_tolerance = ARM_ACTION1_TOL_UNITS;
  settle_active = false;
  shoulder_pending=false; shoulder_delay_ms=0U;
  elbow_pending=false;
  opening_retract=false;
  coordinated=false;
  custom_move=false;
  travel_hold_deviation=false;
  action.timeout_ms=ARM_ACTION1_TIMEOUT_MS;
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
  coordinated=false;shoulder_delay_ms=0U;shoulder_pending=false;
  custom_move=false;
  action.held_axes=0U;
  SelectTarget(!action.at_action1);
  action.state = ARM_ACTION_COUNTDOWN;
  phase_tick = poll_tick = HAL_GetTick();
  action.countdown_seconds = ARM_ACTION1_COUNTDOWN_MS / 1000U;
  return true;
}

bool ArmAction1_MoveToOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{
  return ArmAction1_MoveToOffsetsDelayedShoulderCdeg(offsets,0U);
}

static bool MoveToOffsets(const int32_t offsets[ARM_MOTOR_COUNT], uint32_t delay_ms,
                          bool shoulder_first)
{
  uint8_t i;
  if (offsets==NULL || delay_ms>1000U || !CanStart() || !CheckHold()) return false;
  coordinated=false;
  custom_move=true;
  shoulder_delay_ms=delay_ms; shoulder_pending=false;
  action.held_axes=0U;
  for (i=0U;i<ARM_MOTOR_COUNT;++i) action_cdeg[i]=offsets[i];
  SelectTarget(true);
  MoveAll(shoulder_first, false);
  return action.state==ARM_ACTION_MOVING || action.state==ARM_ACTION_DONE;
}

bool ArmAction1_MoveToOffsetsDelayedShoulderCdeg(const int32_t offsets[ARM_MOTOR_COUNT],
                                               uint32_t delay_ms)
{ return MoveToOffsets(offsets, delay_ms, false); }

bool ArmAction1_MoveFromZeroShoulderFirstCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{ return MoveToOffsets(offsets, 0U, true); }

bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t offsets[ARM_MOTOR_COUNT],
                                          const uint16_t limits[ARM_MOTOR_COUNT])
{
  uint8_t i;
  bool m1_was_reached=action.state==ARM_ACTION_DONE && action.at_action1!=0U;
  int64_t previous_m1=action.target[0];
  if(offsets==NULL || limits==NULL || !CanStart()) return false;
  for(i=0U;i<ARM_MOTOR_COUNT;i++)
    if(limits[i]==0U || limits[i]>(i==0U?ARM_ACTION1_BASE_TURN_RPM:action_rpm[i])) return false;
  if(!CheckHold()) return false;
  coordinated=true;drop_pair=false;shoulder_delay_ms=0U;shoulder_pending=false;
  for(i=0U;i<ARM_MOTOR_COUNT;i++) { action_cdeg[i]=offsets[i];coordinated_limits[i]=limits[i]; }
  SelectTarget(true);
  action.held_axes=m1_was_reached && action.target[0]==previous_m1?1U:0U;
  MoveAll(false, false);
  return action.state==ARM_ACTION_MOVING || action.state==ARM_ACTION_DONE;
}

bool ArmAction1_MoveDropPairCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{
  uint8_t i;
  int64_t previous_m1=action.target[0];
  if(offsets==NULL || action.state!=ARM_ACTION_DONE || !action.at_action1 ||
     !CanStart() || !CheckHold()) return false;
  for(i=1U;i<ARM_MOTOR_COUNT;i++) action_cdeg[i]=offsets[i];
  SelectTarget(true);
  action.target[0]=previous_m1;
  coordinated=true;drop_pair=true;shoulder_delay_ms=0U;shoulder_pending=false;
  action.held_axes=1U;
  MoveAll(false, false);
  return action.state==ARM_ACTION_MOVING || action.state==ARM_ACTION_DONE;
}

static bool ExecuteTarget(bool target_is_action1, bool shoulder_first, bool opening_return)
{
  if (!CanStart()) { return false; }
  if ((action.at_action1 != 0U) == target_is_action1) { return CheckHold(); }
  coordinated=false;shoulder_delay_ms=0U;shoulder_pending=false;
  custom_move=false;
  action.held_axes=0U;
  SelectTarget(target_is_action1);
  MoveAll(shoulder_first, opening_return); /* Rechecks holding before sending UART4 motion. */
  return action.state == ARM_ACTION_MOVING || action.state == ARM_ACTION_DONE;
}

bool ArmAction1_Execute(void) { return ExecuteTarget(true, false, false); }
bool ArmAction1_ExecuteFromZeroShoulderFirst(void) { return ExecuteTarget(true, true, false); }
bool ArmAction1_Retract(void) { return ExecuteTarget(false, false, false); }
bool ArmAction1_RetractOpening(void) { return ExecuteTarget(false, false, true); }
bool ArmAction1_VerifyHold(void) { return CanStart() && CheckHold(); }
#if TASK2_ROUTE_YOLO
bool ArmAction1_ReclaimAimHold(void)
{
  uint8_t i;
  if (!CanStart() || !ReadAll()) return false;
  for (i=0U; i<ARM_MOTOR_COUNT; ++i)
    if ((action.flags[i] & ZDT_STATUS_ENABLED)==0U) return false;
  if (Abs64(action.current[2]-action.start[2])>hold_tolerance) return false;
  /* M1/M2 moved under the aim controller. Keep the original PA0 zero. */
  memcpy(action.start, action.current, sizeof(action.start));
  action.target[0] = action.current[0];
  action.target[1] = action.current[1];
  return true;
}
#endif
bool ArmAction1_VerifyTravelHold(bool allow_pose_deviation)
{ return action.state == ARM_ACTION_DONE && CanStart() && CheckHoldMode(true, allow_pose_deviation); }

HAL_StatusTypeDef ArmAction1_PollSettlingHold(void)
{
  uint8_t i;
  if (!ArmAction1_VerifyTravelHold(true)) return HAL_ERROR;
  for (i=0U; i<ARM_MOTOR_COUNT; ++i)
    if (Abs64(action.current[i]-action.start[i])>PositionTolerance(i,hold_tolerance))
      return HAL_BUSY;
  return HAL_OK;
}

void ArmAction1_Stop(void)
{
  coordinated=false;
  action.held_axes=0U;
  shoulder_pending=false; shoulder_delay_ms=0U;
  elbow_pending=false;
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

static bool DispatchAxis(uint8_t i, int64_t pulses, zdt_sync_t sync)
{
  HAL_StatusTypeDef result;
  if (pulses == 0LL) return true;
  result = ZDT_MovePositionEmm(ZDT_BUS_ARM, (uint8_t)(i + 1U),
      pulses < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW, action.command_rpm[i],
      i==0U && action.command_rpm[i]>ARM_ACTION1_BASE_RPM?
        ARM_ACTION1_BASE_TURN_ACCEL_GRADE:ARM_ACTION1_ACCEL_GRADE,
      (uint32_t)Abs64(pulses), ZDT_MOVE_REL_NOW, sync);
  if (result == HAL_OK) return true;
  Fault(ARM_ACTION_FAULT_COMM, result, (uint8_t)(i + 1U));
  return false;
}

static void MoveAll(bool shoulder_first, bool opening_return)
{
  uint8_t i,order,reference=0U;
  int64_t delta, pulses;
  int64_t distance[ARM_MOTOR_COUNT],speed;
  int64_t estimate,budget;
  HAL_StatusTypeDef result;
  bool queued = false;
  bool staggered_launch=shoulder_delay_ms!=0U;
  bool immediate_launch=shoulder_first || staggered_launch || coordinated;
  if (!CheckHold()) { return; }
  if (shoulder_first)
  {
    for (i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
      if (Abs64(action.current[i] - action.base[i]) > PositionTolerance(i, hold_tolerance))
      {
        Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
        return;
      }
    }
    if (action.target[2] - action.current[2] < shoulder_clearance_units + ARM_ACTION1_ENDPOINT_TOL_UNITS)
    {
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, 3U);
      return;
    }
  }
  opening_retract = opening_return;
  /* The next envelope starts at sampled position, including an accepted
   * endpoint residual. Keep the manually confirmed base and fixed goal. */
  memcpy(action.start, action.current, sizeof(action.start));
  for(i=0U;i<ARM_MOTOR_COUNT;i++) {
    distance[i]=Abs64(action.target[i]-action.current[i]);
    if(coordinated && (action.held_axes & (uint8_t)(1U<<i))!=0U) distance[i]=0LL;
    action.command_rpm[i]=(custom_move || coordinated) ? action_rpm[i] : original_rpm[i];
    if(coordinated && !drop_pair && distance[i]*coordinated_limits[reference]>
        distance[reference]*coordinated_limits[i]) reference=i;
  }
  if(coordinated && drop_pair) {
    action.command_rpm[0]=0U;
    action.command_rpm[1]=ARM_ACTION1_DROP_M2_RPM;
    action.command_rpm[2]=ARM_ACTION1_DROP_M3_RPM;
  } else if(coordinated) for(i=0U;i<ARM_MOTOR_COUNT;i++) {
    speed=distance[reference]==0LL?0LL:
      RoundDivide(distance[i]*coordinated_limits[reference],distance[reference]);
    if(distance[i]!=0LL && speed<1LL) speed=1LL;
    if(speed>coordinated_limits[i]) speed=coordinated_limits[i];
    action.command_rpm[i]=(uint16_t)speed;
  }
  action.timeout_ms=ARM_ACTION1_TIMEOUT_MS;
  if(coordinated) for(i=0U;i<ARM_MOTOR_COUNT;i++) {
    if(action.command_rpm[i]==0U) continue;
    estimate=(distance[i]*60000LL+65536LL*action.command_rpm[i]-1LL)/
      (65536LL*action.command_rpm[i]);
    budget=estimate*2LL+2000LL;
    if(budget>60000LL) budget=60000LL;
    if(budget>(int64_t)action.timeout_ms) action.timeout_ms=(uint32_t)budget;
  }
  shoulder_pending=shoulder_delay_ms!=0U &&
    RoundDivide((action.target[2]-action.current[2])*ZDT_EMM_PULSES_PER_REV,65536LL)!=0LL;
  elbow_pending=shoulder_first;
  action.launch_stage=elbow_pending?4U:(coordinated?3U:(shoulder_pending?1U:0U));
  for (order = 0U; order < ARM_MOTOR_COUNT; order++)
  {
    if (shoulder_first) i=(uint8_t)((order+2U)%3U);
    else i=coordinated?(uint8_t)((order+1U)%3U):
      ((staggered_launch && order<2U)?(uint8_t)(1U-order):order);
    /* Keep the original nominal M1 goal and feedback guards. A small accepted
     * view residual must not turn into a fresh relative yaw move each step. */
    if(coordinated && (action.held_axes & (uint8_t)(1U<<i))!=0U) continue;
    delta = action.target[i] - action.current[i];
    pulses = RoundDivide(delta * ZDT_EMM_PULSES_PER_REV, 65536LL);
    /* A zero-pulse command is not needed and its driver meaning is not
     * guaranteed. Leave that enabled axis holding its current position. */
    if (pulses == 0LL) { continue; }
    if((i==2U && shoulder_pending) || (i==1U && elbow_pending)) continue;
    if (!DispatchAxis(i, pulses, immediate_launch?ZDT_SYNC_NOW:ZDT_SYNC_CACHE)) return;
    queued = true;
  }
  if (!queued && !shoulder_pending)
  {
    action.state = ARM_ACTION_DONE;
    action.at_action1 = action.target_is_action1;
    for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.start[i] = action.target[i]; }
    return;
  }
  if(queued && !immediate_launch) {
    result = ZDT_TriggerSync(ZDT_BUS_ARM);
    if (result != HAL_OK) { Fault(ARM_ACTION_FAULT_COMM, result, 0U); return; }
  }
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
      MoveAll(false, false);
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
  if (elapsed >= action.timeout_ms)
  {
    Fault(ARM_ACTION_FAULT_TIMEOUT, HAL_TIMEOUT, 0U);
    return;
  }
  if (elapsed < (coordinated?ARM_ACTION1_COORD_POLL_MS:ARM_ACTION1_QUIET_MS) ||
      (now_ms-poll_tick<(coordinated?ARM_ACTION1_COORD_POLL_MS:ARM_ACTION1_POLL_MS) &&
       !(shoulder_pending && elapsed>=shoulder_delay_ms)))
  { return; }
  if (!ReadAll()) { return; }
  poll_tick = HAL_GetTick();
  if(shoulder_pending && Abs64(action.current[2]-action.start[2])>hold_tolerance) {
    Fault(ARM_ACTION_FAULT_POSITION,HAL_ERROR,3U); return;
  }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    if ((action.flags[i] & ZDT_STATUS_ENABLED) == 0U)
    {
      Fault(ARM_ACTION_FAULT_ENABLE, HAL_ERROR, (uint8_t)(i + 1U));
      return;
    }
    /* M2 can be moved by the linkage before its own position command. */
    if (i == 1U && elbow_pending) continue;
    delta = action.target[i] - action.start[i];
    travel = action.current[i] - action.start[i];
    if (delta < 0) { travel = -travel; }
    if (travel < -ARM_ACTION1_TOL_UNITS ||
        travel > Abs64(delta) + PositionTolerance(i, ARM_ACTION1_OVERSHOOT_UNITS))
    {
      Fault(ARM_ACTION_FAULT_POSITION, HAL_ERROR, (uint8_t)(i + 1U));
      return;
    }
    if ((action.flags[i] & ZDT_STATUS_IN_POSITION) == 0U ||
        Abs64(action.current[i] - action.target[i]) > PositionTolerance(i, ARM_ACTION1_ENDPOINT_TOL_UNITS))
    { finished = false; }
  }
  if (elbow_pending)
  {
    if (action.current[2] - action.start[2] >= shoulder_clearance_units)
    {
      int64_t pulses=RoundDivide((action.target[1]-action.current[1])*ZDT_EMM_PULSES_PER_REV,65536LL);
      if (!DispatchAxis(1U, pulses, ZDT_SYNC_NOW)) return;
      action.start[1]=action.current[1];
      elbow_pending=false;
      action.launch_stage=5U;
    }
    return;
  }
  if(shoulder_pending) {
    if(elapsed>=shoulder_delay_ms) {
      int64_t pulses=RoundDivide((action.target[2]-action.current[2])*ZDT_EMM_PULSES_PER_REV,65536LL);
      if (!DispatchAxis(2U, pulses, ZDT_SYNC_NOW)) return;
      shoulder_pending=false; shoulder_delay_ms=0U; action.launch_stage=2U;
      settle_active=false;
    }
    return; /* Never report DONE before delayed dispatch and fresh arrival samples. */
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
  if (settle_samples < 3U || HAL_GetTick() - settle_tick <
      (coordinated?ARM_ACTION1_COORD_SETTLE_MS:ARM_ACTION1_SETTLE_MS))
  { return; }
  if (finished)
  {
    action.stop_status = StopAll();
    if (action.stop_status != HAL_OK)
    { Fault(ARM_ACTION_FAULT_COMM, action.stop_status, 0U); return; }
    action.state = ARM_ACTION_DONE;
    shoulder_delay_ms=0U;
    action.at_action1 = action.target_is_action1;
    hold_tolerance = ARM_ACTION1_ENDPOINT_TOL_UNITS;
    for (i = 0U; i < ARM_MOTOR_COUNT; i++) { action.start[i] = action.target[i]; }
  }
}
