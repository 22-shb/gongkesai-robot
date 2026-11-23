#include "arm_action1.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2 = {.Instance = (void *)2};
UART_HandleTypeDef huart3 = {.Instance = (void *)3};
UART_HandleTypeDef huart4 = {.Instance = (void *)4};
static uint32_t tick, transmissions, moves, triggers, enables, stops;
static int64_t position[3], origin[3], queued[3];
static bool enabled[3], moving[3], stalled[3];
static bool photo_retract;
static bool direct_pose_test;
static bool staggered_test;
static bool coordinated_test;
static uint8_t sent_ids[16];
static uint32_t sent_ticks[16],trigger_tick;
static uint8_t coordinated_ids[256];
static unsigned coordinated_count;
static uint8_t rx[8], rx_len, rx_index, fail_move_id, silent_id, silent_code;
static uint8_t deny_enable_id, shift_enable_id, fail_stop_mask, stop_mask;
static int64_t expected_pulses[3] = {-1244, -782, 4942};
static uint8_t expected_move_count = 3U;
static uint16_t expected_rpm[3] = {18, 18, 60};

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout)
{
  uint8_t id = data[0], code = data[1], i;
  uint32_t magnitude, pulses;
  int64_t leg_pulses;
  (void)timeout;
  assert(uart == &huart4 && data[len - 1U] == 0x6BU);
  transmissions++;
  rx_len = rx_index = 0U;
  if (code == 0xFFU)
  {
    assert(id == 0U && len == 4U && data[2] == 0x66U);
    if(!staggered_test && !coordinated_test) assert(moves == (triggers + 1U) * expected_move_count);
    trigger_tick=tick;
    triggers++;
    for (i = 0U; i < 3U; i++) { moving[i] = (staggered_test || coordinated_test) ? queued[i]!=0 : expected_pulses[i]!=0; }
    return HAL_OK;
  }
  assert(id >= 1U && id <= 3U); i = (uint8_t)(id - 1U);
  if (code == 0xF3U)
  {
    assert(len == 6U && data[2] == 0xABU && data[3] == 1U && data[4] == 0U);
    enables++;
    if (id != deny_enable_id) { enabled[i] = true; }
    if (id == shift_enable_id) { position[i] += 1000; }
    return HAL_OK;
  }
  if (code == 0xFEU)
  {
    assert(len == 5U && data[2] == 0x98U && data[3] == 0U);
    stops++; stop_mask |= (uint8_t)(1U << i);
    if (fail_stop_mask & (1U << i)) { return HAL_ERROR; }
    moving[i] = false; queued[i] = 0;
    return HAL_OK;
  }
  if (code == 0xFDU)
  {
    assert(enabled[0] && enabled[1] && enabled[2]);
    assert(len == 13U && data[3] == 0U && data[4] == expected_rpm[i]);
    assert(data[5] == 180U && data[10] == 2U);
    assert(data[11] == ((staggered_test || (coordinated_test && ArmAction1_GetStatus()->launch_stage==3U))?0U:1U));
    if(coordinated_test) { assert(coordinated_count<256U);coordinated_ids[coordinated_count++]=id; }
    if(staggered_test) { assert(moves<16U); sent_ids[moves]=id; sent_ticks[moves]=tick; }
    leg_pulses = ((moves / expected_move_count) % 2U) ?
        -expected_pulses[i] : expected_pulses[i];
    if(direct_pose_test) leg_pulses=expected_pulses[i];
    if (photo_retract && (moves / expected_move_count) == 1U)
    {
      int64_t remaining = origin[i] - position[i];
      int64_t scaled = remaining * ZDT_EMM_PULSES_PER_REV;
      leg_pulses = scaled < 0 ?
          -((-scaled + 32768LL) / 65536LL) :
          (scaled + 32768LL) / 65536LL;
    }
    assert(data[2] == (leg_pulses < 0 ? 1U : 0U));
    pulses = ((uint32_t)data[6] << 24) | ((uint32_t)data[7] << 16) |
             ((uint32_t)data[8] << 8) | data[9];
    assert(pulses != 0U);
    assert((int64_t)pulses == (leg_pulses < 0 ? -leg_pulses : leg_pulses));
    if (!direct_pose_test && !(photo_retract && (moves / expected_move_count) == 1U))
    { assert(position[i] == origin[i] + (((moves / expected_move_count) % 2U) ?
        expected_pulses[i] * 65536 / ZDT_EMM_PULSES_PER_REV : 0)); }
    queued[i] = (int64_t)pulses * 65536 / ZDT_EMM_PULSES_PER_REV;
    if (data[2]) { queued[i] = -queued[i]; }
    if(data[11]==0U) moving[i]=true;
    moves++;
    return id == fail_move_id ? HAL_ERROR : HAL_OK;
  }
  assert(code == 0x36U || code == 0x3AU); /* No clear/homing/Flash/other commands. */
  if (id == silent_id && code == silent_code) { return HAL_OK; }
  rx[0] = id; rx[1] = code;
  if (code == 0x36U)
  {
    magnitude = (uint32_t)(position[i] < 0 ? -position[i] : position[i]);
    rx[2] = position[i] < 0 ? 1U : 0U;
    rx[3] = (uint8_t)(magnitude >> 24); rx[4] = (uint8_t)(magnitude >> 16);
    rx[5] = (uint8_t)(magnitude >> 8); rx[6] = (uint8_t)magnitude;
    rx[7] = 0x6BU; rx_len = 8U;
  }
  else
  {
    rx[2] = (uint8_t)((enabled[i] ? ZDT_STATUS_ENABLED : 0U) |
                     (moving[i] ? 0U : ZDT_STATUS_IN_POSITION) |
                     (stalled[i] ? ZDT_STATUS_STALL : 0U));
    rx[3] = 0x6BU; rx_len = 4U;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *uart, uint8_t *data,
                                  uint16_t len, uint32_t timeout)
{
  assert(len == 1U);
  if (uart == &huart4 && rx_index < rx_len)
  { *data = rx[rx_index++]; return HAL_OK; }
  tick += timeout; return HAL_TIMEOUT;
}

static void Reset(void)
{
  tick = transmissions = moves = triggers = enables = stops = 0U;
  fail_move_id = silent_id = silent_code = deny_enable_id = shift_enable_id = 0U;
  fail_stop_mask = stop_mask = rx_len = rx_index = 0U;
  photo_retract = false;
  direct_pose_test = false;
  staggered_test=false;
  coordinated_test=false;expected_rpm[0]=expected_rpm[1]=18U;expected_rpm[2]=60U;
  coordinated_count=0U;
  expected_pulses[0] = -1244;
  expected_pulses[1] = -782;
  expected_pulses[2] = 4942;
  expected_move_count = 3U;
  memset(enabled, 0, sizeof(enabled)); memset(moving, 0, sizeof(moving));
  memset(stalled, 0, sizeof(stalled)); memset(queued, 0, sizeof(queued));
  /* Each boot can report a DIFFERENT cumulative zero frame. */
  origin[0] = -123456; origin[1] = 345678; origin[2] = -567890;
  memcpy(position, origin, sizeof(position));
  assert(ZDT_Init() == HAL_OK);
  ArmAction1_Init();
}
static void Step(uint32_t ms) { tick += ms; ArmAction1_Update(tick); }
static void Begin(void)
{
  assert(ArmAction1_ConfirmZero());
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_READY);
  assert(enables == 3U && moves == 0U && triggers == 0U);
  assert(ArmAction1_Start());
  Step(ARM_ACTION1_COUNTDOWN_MS);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  assert(moves == 3U && triggers == 1U);
}
static void FinishMotors(void)
{
  uint8_t i;
  for (i = 0; i < 3U; i++)
  {
    position[i] += queued[i]; moving[i] = false;
  }
}

static void FinishAndSettle(void)
{
  FinishMotors(); Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  Step(100); Step(100); Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
}

int main(void)
{
  uint32_t sent;
  uint8_t i;
  /* A small residual near the taught target must settle, not trip MOVE. */
  Reset(); assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Execute());
  FinishMotors();
  position[0] = ArmAction1_GetStatus()->target[0] + 214;
  position[1] = ArmAction1_GetStatus()->target[1] - 106;
  position[2] = ArmAction1_GetStatus()->target[2] - 105;
  Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_NONE);
  Step(100); Step(100); Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
  assert(ArmAction1_VerifyHold());
  photo_retract = true;
  assert(ArmAction1_Retract());
  Step(100); /* Delayed first motion feedback at the accepted residual. */
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  FinishAndSettle();
  assert(!ArmAction1_GetStatus()->at_action1);
  for (i = 0U; i < 3U; i++)
  {
    assert(ArmAction1_GetStatus()->base[i] == origin[i]);
    assert(position[i] - origin[i] >= -10 && position[i] - origin[i] <= 10);
  }
  assert(ArmAction1_VerifyHold());

  Reset(); Begin(); FinishMotors(); Step(100);
  Step(350); /* Elapsed time with only two observations is insufficient. */
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);

  /* Endpoint window crossings and small continuing travel are not stable. */
  Reset(); assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Execute());
  FinishMotors(); Step(100);
  position[0] += 41; Step(100); /* Reset stability anchor, inside +/-2 degrees. */
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  position[0] = ArmAction1_GetStatus()->target[0] + 365; Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  position[0] = ArmAction1_GetStatus()->target[0]; Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  moving[1] = true; Step(100); /* All three in-position flags are required. */
  moving[1] = false; Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  Step(100); Step(100); Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);

  Reset(); Begin(); FinishMotors();
  position[0] = ArmAction1_GetStatus()->target[0] - 546; Step(100);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  position[0]--; Step(100);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  assert(ArmAction1_GetStatus()->fault_axis == 1U && stop_mask == 7U);
  Reset(); Begin(); FinishMotors();
  position[1] = ArmAction1_GetStatus()->target[1] - 547; Step(100);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  assert(ArmAction1_GetStatus()->fault_axis == 2U);
  Reset(); Begin(); position[0] = origin[0] + 201; Step(100);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  Reset(); Begin(); FinishMotors();
  position[0] = ArmAction1_GetStatus()->target[0] + 365; Step(100);
  Step(15000);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_TIMEOUT);

  Reset(); assert(!ArmAction1_Retract() && !ArmAction1_VerifyHold());
  assert(transmissions == 0U);
  assert(ArmAction1_ConfirmZero());
  assert(ArmAction1_Retract() && moves == 0U); /* Already at fixed zero. */
  assert(ArmAction1_Execute());
  sent = transmissions;
  assert(!ArmAction1_Retract() && !ArmAction1_VerifyHold());
  assert(transmissions == sent);
  FinishAndSettle();
  assert(ArmAction1_VerifyHold());
  assert(ArmAction1_Retract() && moves == 6U && triggers == 2U);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  assert(ArmAction1_GetStatus()->target_is_action1 == 0U);
  FinishAndSettle();
  assert(ArmAction1_Retract() && moves == 6U); /* No replay or toggle. */
  for (i = 0U; i < 3U; i++) { assert(position[i] == origin[i]); }
  position[2] += 1000;
  assert(!ArmAction1_VerifyHold()); assert(stop_mask == 7U);
  assert(ArmAction1_GetStatus()->fault_axis == 3U);
  assert(ArmAction1_GetStatus()->fault_state == ARM_ACTION_DONE);
  assert(ArmAction1_GetStatus()->hal_status == HAL_ERROR);
  for (i = 0U; i < 3U; i++)
  {
    /* Position fault H1 must not hide valid feedback as READ H1. */
    assert(ArmAction1_GetStatus()->feedback_status[i] == HAL_OK);
    assert(ArmAction1_GetStatus()->fault_reference[i] == origin[i]);
  }
  fail_stop_mask = 2U;
  ArmAction1_Stop(); /* Sequence stop must retain the original fault snapshot. */
  assert(ArmAction1_GetStatus()->stop_status == HAL_ERROR);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  assert(ArmAction1_GetStatus()->fault_axis == 3U);
  assert(ArmAction1_GetStatus()->fault_state == ARM_ACTION_DONE);

  Reset(); assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Execute());
  FinishAndSettle();
  position[2] = ArmAction1_GetStatus()->target[2] + 364;
  assert(ArmAction1_VerifyHold()); /* Settled endpoint uses the 2-degree band. */
  position[2]++;
  assert(!ArmAction1_VerifyHold()); /* Arrival followed by post-stop drift. */
  assert(ArmAction1_GetStatus()->fault_state == ARM_ACTION_DONE);
  assert(ArmAction1_GetStatus()->fault_axis == 3U);
  assert(ArmAction1_GetStatus()->current[2] - ArmAction1_GetStatus()->fault_reference[2] == 365);
  assert(ArmAction1_GetStatus()->feedback_status[2] == HAL_OK);

  Reset();
  assert(!ArmAction1_Execute());
  assert(transmissions == 0U); /* No implicit physical zero or boot motion. */
  assert(ArmAction1_ConfirmZero());
  sent = tick;
  assert(ArmAction1_Execute());
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  assert(moves == 3U && triggers == 1U);
  assert(tick - sent < ARM_ACTION1_COUNTDOWN_MS); /* Immediate UART4 dispatch. */
  assert(ArmAction1_GetStatus()->countdown_seconds == 0U);
  sent = transmissions;
  assert(!ArmAction1_Execute());
  assert(transmissions == sent); /* Active duplicate cannot queue or reverse. */
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
  assert(ArmAction1_Execute()); /* Completed fixed goal is idempotent. */
  assert(moves == 3U && triggers == 1U && ArmAction1_GetStatus()->at_action1);
  assert(ArmAction1_Start()); /* Explicit PA0 API may still request home. */
  sent = transmissions;
  assert(!ArmAction1_Execute());
  assert(transmissions == sent); /* Do not replace an existing countdown. */
  Step(ARM_ACTION1_COUNTDOWN_MS); FinishAndSettle();
  assert(!ArmAction1_GetStatus()->at_action1);
  assert(ArmAction1_Execute());
  assert(moves == 9U && triggers == 3U);
  FinishAndSettle();
  for (i = 0U; i < 3U; i++)
  { assert(ArmAction1_GetStatus()->base[i] == origin[i]); }
  position[1] += 1000;
  assert(!ArmAction1_Execute()); /* Already-done success still checks holding. */
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  assert(moves == 9U && stop_mask == 7U);
  sent = transmissions;
  assert(!ArmAction1_Execute()); assert(transmissions == sent);

  Reset(); assert(ArmAction1_ConfirmZero()); fail_move_id = 2U;
  assert(!ArmAction1_Execute());
  assert(moves == 2U && triggers == 0U && stop_mask == 7U);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_FAULT);
  Reset(); assert(ArmAction1_ConfirmZero()); enabled[0] = false;
  assert(!ArmAction1_Execute());
  assert(moves == 0U && ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_ENABLE);
  Reset(); assert(ArmAction1_ConfirmZero()); silent_id = 3U; silent_code = 0x36U;
  assert(!ArmAction1_Execute());
  assert(moves == 0U && ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_COMM);
  assert(ArmAction1_GetStatus()->feedback_status[0] == HAL_OK);
  assert(ArmAction1_GetStatus()->feedback_status[1] == HAL_OK);
  assert(ArmAction1_GetStatus()->feedback_status[2] == HAL_TIMEOUT);
  Reset(); assert(ArmAction1_ConfirmZero()); ArmAction1_Stop();
  sent = transmissions;
  assert(!ArmAction1_Execute()); assert(transmissions == sent);
  Reset(); tick = UINT32_MAX - 30U;
  assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Execute());
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);

  Reset();
  assert(!ArmAction1_Start()); Step(100000U);
  assert(transmissions == 0U); /* No boot movement or automatic zero. */
  assert(ArmAction1_ConfirmZero());
  for (i = 0; i < 3U; i++) { assert(ArmAction1_GetStatus()->base[i] == origin[i]); }
  assert(ArmAction1_GetStatus()->target[2] - origin[2] > 65536);
  assert(!ArmAction1_ConfirmZero());
  assert(moves == 0U && triggers == 0U);
  assert(ArmAction1_Start()); assert(!ArmAction1_Start());
  Step(ARM_ACTION1_COUNTDOWN_MS - 1U); assert(moves == 0U);
  Step(1U); assert(moves == 3U && triggers == 1U);
  sent = transmissions; Step(ARM_ACTION1_QUIET_MS - 1U);
  assert(transmissions == sent);
  Step(1U); assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING);
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE && stops == 3U);
  for (i = 0U; i < 3U; i++)
  { assert(enabled[i]); assert(position[i] - origin[i] == expected_pulses[i] * 65536 / 3200); }
  sent = transmissions;
  Step(100000U); assert(transmissions == sent); /* Completion never auto-replays. */
  assert(ArmAction1_GetStatus()->at_action1 == 1U);
  assert(ArmAction1_Start()); Step(ARM_ACTION1_COUNTDOWN_MS);
  assert(moves == 6U && triggers == 2U);
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
  assert(ArmAction1_GetStatus()->at_action1 == 0U);
  for (i = 0U; i < 3U; i++)
  { assert(position[i] == origin[i] && ArmAction1_GetStatus()->base[i] == origin[i]); }
  assert(ArmAction1_Start()); Step(ARM_ACTION1_COUNTDOWN_MS);
  assert(moves == 9U && triggers == 3U);
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->at_action1 == 1U);

  Reset(); silent_id = 2U; silent_code = 0x36U;
  assert(!ArmAction1_ConfirmZero()); assert(enables == 0U && moves == 0U);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_COMM && stop_mask == 7U);
  Reset(); enabled[1] = true;
  assert(!ArmAction1_ConfirmZero()); assert(enables == 0U && moves == 0U);
  Reset(); deny_enable_id = 2U;
  assert(!ArmAction1_ConfirmZero()); assert(moves == 0U && stop_mask == 7U);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_ENABLE);
  Reset(); shift_enable_id = 3U;
  assert(!ArmAction1_ConfirmZero()); assert(moves == 0U && stop_mask == 7U);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);

  Reset(); assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Start());
  position[0] += 1000; Step(ARM_ACTION1_POLL_MS);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_FAULT && moves == 0U);
  Reset(); assert(ArmAction1_ConfirmZero()); assert(ArmAction1_Start());
  fail_move_id = 2U; Step(ARM_ACTION1_COUNTDOWN_MS);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_FAULT && moves == 2U && triggers == 0U);
  assert(stop_mask == 7U);
  Reset(); Begin(); position[1] += 1000; Step(ARM_ACTION1_QUIET_MS);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION && stop_mask == 7U);
  assert(ArmAction1_GetStatus()->fault_axis == 2U);
  assert(ArmAction1_GetStatus()->fault_state == ARM_ACTION_MOVING);
  for (i = 0U; i < 3U; i++)
  {
    assert(ArmAction1_GetStatus()->feedback_status[i] == HAL_OK);
    assert(ArmAction1_GetStatus()->fault_reference[i] == ArmAction1_GetStatus()->target[i]);
  }
  Reset(); Begin(); FinishAndSettle();
  assert(ArmAction1_Start()); Step(ARM_ACTION1_COUNTDOWN_MS);
  position[2] += 1000; Step(ARM_ACTION1_QUIET_MS); /* Away from zero on return. */
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION && stop_mask == 7U);
  Reset(); Begin(); stalled[2] = true; Step(ARM_ACTION1_QUIET_MS);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_STALL && stop_mask == 7U);
  Reset(); Begin(); enabled[0] = false; Step(ARM_ACTION1_QUIET_MS);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_ENABLE && stop_mask == 7U);
  Reset(); Begin(); silent_id = 3U; silent_code = 0x3AU; Step(ARM_ACTION1_QUIET_MS);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_COMM && stop_mask == 7U);
  Reset(); Begin(); moving[0] = moving[1] = moving[2] = false;
  Step(ARM_ACTION1_QUIET_MS);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_MOVING); /* Flags alone insufficient. */
  Step(ARM_ACTION1_TIMEOUT_MS);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_TIMEOUT && stop_mask == 7U);
  Reset(); Begin(); ArmAction1_Stop();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_STOPPED && stop_mask == 7U);
  assert(!ArmAction1_Start()); assert(enabled[0] && enabled[1] && enabled[2]);
  Reset(); Begin(); fail_stop_mask = 2U; ArmAction1_Stop();
  assert(stop_mask == 7U && ArmAction1_GetStatus()->stop_status == HAL_ERROR);
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_FAULT);
  Reset(); tick = UINT32_MAX - 30U; Begin(); FinishAndSettle();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
  /* The isolated IK probe can set a small goal after zero capture, and the
   * original taught goal is restored at the next boot. */
  Reset();
  {
    const int32_t zero_cdeg[3] = {0, 0, 0};
    assert(ArmAction1_ConfirmZero());
    assert(ArmAction1_SetActionOffsetsCdeg(zero_cdeg));
    assert(ArmAction1_Execute());
    assert(ArmAction1_GetStatus()->state == ARM_ACTION_DONE);
    assert(moves == 0U && triggers == 0U);
  }
  Reset();
  {
    const int32_t ik_cdeg[3] = {0, -2151, 90};
    assert(!ArmAction1_SetActionOffsetsCdeg(ik_cdeg));
    assert(ArmAction1_ConfirmZero());
    assert(ArmAction1_SetActionOffsetsCdeg(ik_cdeg));
    expected_pulses[0] = 0; expected_pulses[1] = -191; expected_pulses[2] = 8;
    expected_move_count = 2U;
    assert(ArmAction1_Start()); Step(ARM_ACTION1_COUNTDOWN_MS);
    assert(!ArmAction1_SetActionOffsetsCdeg(ik_cdeg));
    FinishAndSettle();
    assert(ArmAction1_GetStatus()->at_action1 == 1U);
    assert(ArmAction1_Start()); Step(ARM_ACTION1_COUNTDOWN_MS);
    FinishAndSettle();
    assert(ArmAction1_GetStatus()->at_action1 == 0U);
  }
  Reset(); ArmAction1_Stop();
  assert(ArmAction1_GetStatus()->state == ARM_ACTION_STOPPED && stop_mask == 7U);
  assert(enables == 0U && moves == 0U && triggers == 0U);
  assert(!ArmAction1_ConfirmZero() && !ArmAction1_Start());
  puts("arm_action1: immediate fixed action, duplicate gating, manual zero, alternating poses, UART4 sync, stop and faults PASS");
  return 0;
}
