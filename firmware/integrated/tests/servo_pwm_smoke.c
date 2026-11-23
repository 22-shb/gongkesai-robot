#include "servo_pwm.h"
#include "tim.h"
#include <assert.h>
#include <stdio.h>

TIM_HandleTypeDef htim1, htim2;
static uint32_t divider, pclk, compares[2], active[2], starts, stops, fail_channel;
static uint32_t updates;
static HAL_StatusTypeDef update_result;
static TIM_HandleTypeDef *fail_update_timer;
static uint32_t elapsed, frames, checkpoints, scan, writes[2];
static uint8_t verify_sweep, seen_min[2], seen_max[2];

static uint32_t Index(uint32_t channel)
{
  assert(channel == TIM_CHANNEL_1 || channel == TIM_CHANNEL_2);
  return channel == TIM_CHANNEL_1 ? 0U : 1U;
}

void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clocks, uint32_t *latency)
{ clocks->APB1CLKDivider = RCC_HCLK_DIV4; clocks->APB2CLKDivider = divider; *latency = 5U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return pclk; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 42000000U; }

static uint32_t PhysicalIndex(const TIM_HandleTypeDef *timer, uint32_t channel)
{
  assert((timer == &htim1 && channel == TIM_CHANNEL_1) ||
         (timer == &htim2 && channel == TIM_CHANNEL_3));
  return timer == &htim1 ? 0U : 1U;
}

HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *timer, uint32_t source)
{
  uint32_t index = timer == &htim1 ? 0U : 1U;
  assert((timer == &htim1 || timer == &htim2) && source == TIM_EVENTSOURCE_UPDATE && starts == 0U);
  updates |= 1U << index;
  if (timer == fail_update_timer) { return update_result; }
  active[index] = compares[index];
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  uint32_t index = PhysicalIndex(timer, channel);
  assert((updates & (1U << index)) && active[index] == compares[index]);
  ++starts;
  return channel == fail_channel ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{ assert(timer == &htim1 && channel == TIM_CHANNEL_1); ++stops; return HAL_OK; }
void HAL_Delay(uint32_t ms)
{ elapsed += ms; if (ms == 20U) { ++frames; } }

uint32_t ServoMock_GetCompare(TIM_HandleTypeDef *timer, uint32_t channel)
{ return compares[PhysicalIndex(timer, channel)]; }

void ServoMock_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
  uint32_t index = PhysicalIndex(timer, channel);
  assert(value >= 500U && value <= 2500U);
  if (verify_sweep && checkpoints != 0U)
  {
    uint32_t old = compares[index];
    assert(index == scan);
    assert(compares[1U - index] == 1500U);
    assert(value > old ? value - old <= 8U : old - value <= 8U);
    ++writes[index];
    if (value == 500U) { seen_min[index] = 1U; }
    if (value == 2500U) { assert(seen_min[index]); seen_max[index] = 1U; }
  }
  compares[index] = value;
}

static void Checkpoint(uint32_t channel, uint16_t target)
{
  static const uint16_t expected[] = {0U, 45U, 90U, 135U, 180U, 225U, 270U, 135U};
  assert(checkpoints < 16U);
  scan = checkpoints / 8U;
  assert(Index(channel) == scan && target == expected[checkpoints % 8U]);
  ++checkpoints;
}

static void ResetMock(void)
{
  uint32_t i;
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 167U;
  htim1.Init.Period = 19999U;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.RepetitionCounter = 0U;
  htim2 = htim1;
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83U;
  divider = RCC_HCLK_DIV2; pclk = 84000000U;
  starts = stops = elapsed = frames = checkpoints = scan = verify_sweep = 0U;
  fail_channel = 99U; updates = 0U; update_result = HAL_OK;
  fail_update_timer = 0;
  for (i = 0U; i < 2U; ++i)
  { compares[i] = active[i] = writes[i] = seen_min[i] = seen_max[i] = 0U; }
}

int main(void)
{
  uint16_t angle, previous = 0U;
  ResetMock();
  assert(ServoPWM_SetAngle(TIM_CHANNEL_1, 135U) == HAL_ERROR);
  assert(ServoPWM_Test270(0) == HAL_ERROR);
  for (angle = 0U; angle <= 270U; ++angle)
  {
    uint16_t pulse = ServoPWM_AngleToPulseUs(angle);
    assert(pulse >= 500U && pulse <= 2500U && pulse >= previous);
    /* Integer rounding error is at most half a microsecond. */
    int32_t error = (int32_t)(pulse - 500U) * 270 - (int32_t)angle * 2000;
    assert(error >= -135 && error <= 135);
    previous = pulse;
  }
  assert(ServoPWM_AngleToPulseUs(0U) == 500U);
  assert(ServoPWM_AngleToPulseUs(135U) == 1500U);
  assert(ServoPWM_AngleToPulseUs(270U) == 2500U);
  assert(ServoPWM_AngleToPulseUs(271U) == 0U);
  assert(ServoPWM_AngleToPulseUs(65535U) == 0U);

  htim1.Init.Prescaler = 168U;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 0U);
  htim1.Init.Prescaler = 167U; htim1.Init.Period = 9999U;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 0U);
  ResetMock(); pclk = 81000000U;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 0U);
  ResetMock(); fail_channel = TIM_CHANNEL_1;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 1U && stops == 0U);
  ResetMock(); htim2.Init.Prescaler = 167U;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 0U);
  ResetMock(); fail_channel = TIM_CHANNEL_3;
  assert(ServoPWM_Init() == HAL_ERROR && starts == 2U && stops == 1U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_1, 0U) == HAL_ERROR);

  ResetMock();
  assert(ServoPWM_InitCh1AtAngle(271U) == HAL_ERROR && starts == 0U);
  assert(ServoPWM_InitCh1AtAngle(20U) == HAL_OK && starts == 1U);
  assert(compares[0] == 648U && compares[1] == 0U && updates == 1U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2, 0U) == HAL_ERROR);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_1, 20U) == HAL_OK);
  assert(compares[0] == 648U);

  /* Neither output may emit the old center pulse before the requested pose. */
  ResetMock();
  assert(ServoPWM_InitAtAngles(271U,0U) == HAL_ERROR && starts == 0U && updates == 0U);
  assert(ServoPWM_InitAtAngles(20U,271U) == HAL_ERROR && starts == 0U && updates == 0U);
  assert(ServoPWM_InitAtAngles(20U,0U) == HAL_OK && starts == 2U && updates == 3U);
  assert(active[0] == 648U && active[1] == 500U);
  assert(compares[0] == 648U && compares[1] == 500U && elapsed == 0U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2,0U) == HAL_OK && compares[1] == 500U);
  assert(ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,0U));
  ResetMock(); fail_update_timer = &htim2; update_result = HAL_BUSY;
  assert(ServoPWM_InitAtAngles(20U,0U) == HAL_BUSY && starts == 0U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2,0U) == HAL_ERROR);
  ResetMock(); fail_channel = TIM_CHANNEL_3;
  assert(ServoPWM_InitAtAngles(20U,0U) == HAL_ERROR && starts == 2U && stops == 1U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_1,20U) == HAL_ERROR);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2,0U) == HAL_ERROR);
  puts("servo startup: CH1 first pulse 648us/20deg, CH2 first pulse 500us/0deg, preload and rollback PASS");
  ResetMock();
  assert(ServoPWM_Init() == HAL_OK && starts == 2U);
  assert(compares[0] == 1500U && compares[1] == 1500U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_1, 271U) == HAL_ERROR);
  assert(ServoPWM_SetAngle(8U, 135U) == HAL_ERROR);
  assert(compares[0] == 1500U && compares[1] == 1500U);
  verify_sweep = 1U;
  assert(ServoPWM_Test270(Checkpoint) == HAL_OK);
  assert(checkpoints == 16U && frames == 1080U && elapsed == 39600U);
  for (uint32_t i = 0U; i < 2U; ++i)
  { assert(writes[i] == 540U && seen_min[i] && seen_max[i] && compares[i] == 1500U); }
  puts("servo_pwm: PASS (two channels, 0..270 deg, 39.6 s simulated sweep)");
  return 0;
}
