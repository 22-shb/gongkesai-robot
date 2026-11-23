#include "task2_board.h"
#include "target_config.h"
#include "arm_action1.h"
#include "chassis_task1.h"
#include "main.h"
#include "servo_pwm.h"
#include "usart.h"
#include "zdt_x42s.h"
#if TASK3_ROUTE_YOLO
#include "task3_config.h"
#endif

typedef enum { IDLE, AIM, PULSE, OBSERVE, DONE, FAILED } Task2Phase;
/* Task 3 V2 observation pose, in motor shaft centidegrees from PA0 zero. */
#if TASK3_ROUTE_YOLO
static const int32_t task3_view_pose[3] = TASK3_VIEW_CDEG;
static const uint16_t task3_view_rpm[3] = TASK3_VIEW_RPM;
#else
static const int32_t task3_view_pose[3] = {26000L, 11000L, 9000L};
static const uint16_t task3_view_rpm[3] = {18U, 18U, 20U};
#endif
static Task2Phase phase;
static TargetControl target;
static TargetParser parser;
static uint32_t started, feedback_tick, pulse_tick;

static bool Camera(uint8_t color)
{
  uint8_t command[6] = {0xA5U, 0U, color, 0x5AU, 'O', 'K'};
  command[1] = color ? 3U : 0U;
  TargetParser_Reset(&parser);
  return HAL_UART_Transmit(&huart5, command, color ? 6U : 4U, 5U) == HAL_OK;
}

static bool StopAxes(void)
{
  HAL_StatusTypeDef first = ZDT_Stop(ZDT_BUS_ARM, 1U, ZDT_SYNC_NOW);
  HAL_StatusTypeDef second = ZDT_Stop(ZDT_BUS_ARM, 2U, ZDT_SYNC_NOW);
  return first == HAL_OK && second == HAL_OK;
}

static bool MoveAxis(uint8_t axis, int32_t delta)
{
  int64_t magnitude = delta < 0 ? -(int64_t)delta : delta;
  uint32_t pulses = (uint32_t)((magnitude * 3200LL + 18000LL) / 36000LL);
  return ZDT_MovePositionEmm(ZDT_BUS_ARM, axis, delta < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW,
      axis == 1U ? 3U : 2U, 20U, pulses, ZDT_MOVE_REL_NOW, ZDT_SYNC_NOW) == HAL_OK;
}

static bool TrackAxes(int16_t x, int16_t y)
{
  uint8_t axis;
  int16_t rpm[2] = {x, y};
  for (axis = 1U; axis <= 2U; ++axis)
  {
    int16_t speed = rpm[axis - 1U];
    if (ZDT_SetSpeedEmm(ZDT_BUS_ARM, axis, speed < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW,
          (uint16_t)(speed < 0 ? -speed : speed), TARGET_TRACK_ACCEL, ZDT_SYNC_CACHE) != HAL_OK)
      return false;
  }
  return ZDT_TriggerSync(ZDT_BUS_ARM) == HAL_OK;
}

bool Task2Board_PrepareObservation(void)
{
  static const int32_t pose[3] = TARGET_PREP_CDEG;
  static const uint16_t rpm[3] = TARGET_PREP_RPM;
  const ArmAction1Status *arm = ArmAction1_GetStatus();
  bool at_view = arm->state == ARM_ACTION_DONE && arm->zero_valid;
  uint8_t axis;
  if (ServoPWM_SetAngle(TIM_CHANNEL_1, TARGET_PREP_CH1_DEG) != HAL_OK ||
      ServoPWM_SetAngle(TIM_CHANNEL_2, 0U) != HAL_OK) return false;
  for (axis = 0U; axis < ARM_MOTOR_COUNT && at_view; ++axis)
  {
    int64_t error = arm->target[axis] - arm->base[axis] -
                    (int64_t)pose[axis]*65536LL/36000LL;
    /* Allow one command pulse of quantization in the nominal target. */
    at_view = error >= -21LL && error <= 21LL;
  }
  return at_view ? ArmAction1_VerifyHold() :
                   ArmAction1_MoveToOffsetsCoordinatedCdeg(pose, rpm);
}

bool Task2Board_Start(uint8_t color, uint32_t now)
{
  const TargetIO io = {Task2Board_PrepareObservation, Camera, StopAxes, MoveAxis, TrackAxes};
  Target_Init(&target, io, color);
  started = feedback_tick = now;
  phase = AIM;
  if (!Target_Start(&target, now))
  {
    if (target.error == TARGET_ERR_QR_COLOR) phase = FAILED;
    else Task2Board_Stop();
    return false;
  }
  return true;
}

bool Task2Board_Active(void) { return phase == AIM || phase == PULSE || phase == OBSERVE; }
bool Task2Board_Done(void) { return phase == DONE; }
bool Task2Board_Failed(void) { return phase == FAILED; }
const TargetControl *Task2Board_Target(void) { return &target; }

void Task2Board_Stop(void)
{
  if (!Task2Board_Active()) return;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  (void)Camera(0U);
  (void)StopAxes();
  phase = FAILED;
}

void Task2Board_RxByte(uint8_t byte, uint32_t tick)
{
  TargetFrame frame;
  int result;
  if (phase != AIM) return;
  result = TargetParser_Byte(&parser, byte, tick, &frame);
  if (result < 0) Target_Invalidate(&target, HAL_GetTick());
  if (result > 0) Target_Report(&target, &frame, tick, HAL_GetTick());
}

void Task2Board_RxGap(bool fatal)
{
  if (phase != AIM) return;
  TargetParser_Reset(&parser);
  if (fatal) Target_Fault(&target, TARGET_ERR_IO, HAL_GetTick());
  else Target_Invalidate(&target, HAL_GetTick());
}

void Task2Board_Update(uint32_t now)
{
  const ArmAction1Status *arm = ArmAction1_GetStatus();
  if (phase == AIM)
  {
    if (now - started >= TARGET_PREP_TIMEOUT_MS + TARGET_SEARCH_TIMEOUT_MS)
      Target_Fault(&target, TARGET_ERR_TIMEOUT, now);
    if (target.state == TARGET_PREP)
    {
      ArmAction1_Update(now);
      if (arm->state == ARM_ACTION_FAULT || arm->state == ARM_ACTION_STOPPED)
        Target_Fault(&target, TARGET_ERR_PREP, HAL_GetTick());
      else if (arm->state == ARM_ACTION_DONE)
      {
        if (ArmAction1_VerifyHold()) Target_Prepared(&target, arm->current, HAL_GetTick());
        else Target_Fault(&target, TARGET_ERR_PREP, HAL_GetTick());
      }
    }
    if (target.state == TARGET_VERIFY && now - feedback_tick >= TARGET_DONE_POLL_MS)
    {
      int64_t pos = 0;
      bool ok = ZDT_ReadPosition(ZDT_BUS_ARM, 1U, &pos, 12U) == HAL_OK;
      feedback_tick = HAL_GetTick();
      Target_Feedback(&target, 1U, ok, pos, 1U, feedback_tick);
    }
    Target_Update(&target, HAL_GetTick());
    if (target.state == TARGET_FAULT) { Task2Board_Stop(); return; }
    if (target.state == TARGET_DONE)
    {
      if (!ArmAction1_ReclaimAimHold()) { Task2Board_Stop(); return; }
      pulse_tick = HAL_GetTick();
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
      phase = PULSE;
    }
  }
  else if (phase == PULSE && now - pulse_tick >= TASK1_PA1_PULSE_MS)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    if (!ArmAction1_MoveToOffsetsCoordinatedCdeg(task3_view_pose, task3_view_rpm))
    { Task2Board_Stop(); return; }
    phase = OBSERVE;
  }
  else if (phase == OBSERVE)
  {
    ArmAction1_Update(now);
    if (arm->state == ARM_ACTION_FAULT || arm->state == ARM_ACTION_STOPPED)
      Task2Board_Stop();
    else if (arm->state == ARM_ACTION_DONE)
    {
      if (ArmAction1_VerifyHold() &&
          ServoPWM_SetAngle(TIM_CHANNEL_1, 90U) == HAL_OK &&
          ServoPWM_SetAngle(TIM_CHANNEL_2, 90U) == HAL_OK)
        phase = DONE;
      else Task2Board_Stop();
    }
  }
}
