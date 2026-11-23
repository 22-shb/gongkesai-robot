#include "servo_pwm.h"
#include "tim.h"

static uint8_t servo_ready;
static uint8_t servo_ch2_ready;

uint16_t ServoPWM_AngleToPulseUs(uint16_t angle_deg)
{
  if (angle_deg > SERVO_PWM_MAX_DEG) { return 0U; }
  return (uint16_t)(SERVO_PWM_MIN_US +
      ((uint32_t)angle_deg * (SERVO_PWM_MAX_US - SERVO_PWM_MIN_US) +
       SERVO_PWM_MAX_DEG / 2U) / SERVO_PWM_MAX_DEG);
}

static bool TimerHasServoTiming(const TIM_HandleTypeDef *timer, uint32_t timer_hz)
{
  /* CCR units are microseconds with a 1 MHz counter and a 20 ms period. */
  return (uint64_t)timer_hz == ((uint64_t)timer->Init.Prescaler + 1U) * 1000000U &&
         timer->Init.Period == 19999U && timer->Init.CounterMode == TIM_COUNTERMODE_UP;
}

static HAL_StatusTypeDef ServoPWM_InitChannels(uint16_t ch1_us, uint16_t ch2_us,
                                                uint8_t start_ch2)
{
  RCC_ClkInitTypeDef clocks = {0};
  uint32_t flash_latency, timer_hz;
  HAL_StatusTypeDef result;

  servo_ready = 0U;
  servo_ch2_ready = 0U;
  HAL_RCC_GetClockConfig(&clocks, &flash_latency);
  timer_hz = HAL_RCC_GetPCLK2Freq();
  if (clocks.APB2CLKDivider != RCC_HCLK_DIV1) { timer_hz *= 2U; }
  if (htim1.Instance != TIM1 || !TimerHasServoTiming(&htim1, timer_hz) ||
      htim1.Init.RepetitionCounter != 0U)
  { return HAL_ERROR; }
  if (start_ch2 != 0U)
  {
    timer_hz = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1) { timer_hz *= 2U; }
    if (htim2.Instance != TIM2 || !TimerHasServoTiming(&htim2, timer_hz))
    { return HAL_ERROR; }
  }

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ch1_us);
  /* Transfer the preloaded compares before enabling the PWM outputs. */
  result = HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
  if (result != HAL_OK) { return result; }
  if (start_ch2 != 0U)
  {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, ch2_us);
    result = HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE);
    if (result != HAL_OK) { return result; }
  }
  result = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  if (result != HAL_OK) { return result; }
  if (start_ch2 != 0U)
  {
    result = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    if (result != HAL_OK)
    {
      (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
      return result;
    }
    servo_ch2_ready = 1U;
  }
  servo_ready = 1U;
  return HAL_OK;
}

HAL_StatusTypeDef ServoPWM_Init(void)
{
  return ServoPWM_InitChannels(1500U, 1500U, 1U);
}

HAL_StatusTypeDef ServoPWM_InitAtAngles(uint16_t ch1_angle_deg,
                                       uint16_t ch2_angle_deg)
{
  uint16_t ch1_pulse = ServoPWM_AngleToPulseUs(ch1_angle_deg);
  uint16_t ch2_pulse = ServoPWM_AngleToPulseUs(ch2_angle_deg);
  if (ch1_pulse == 0U || ch2_pulse == 0U) { return HAL_ERROR; }
  return ServoPWM_InitChannels(ch1_pulse, ch2_pulse, 1U);
}
HAL_StatusTypeDef ServoPWM_InitCh1AtAngle(uint16_t angle_deg)
{
  uint16_t pulse = ServoPWM_AngleToPulseUs(angle_deg);
  return (pulse == 0U) ? HAL_ERROR : ServoPWM_InitChannels(pulse, 1500U, 0U);
}

HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel, uint16_t angle_deg)
{
  uint16_t pulse = ServoPWM_AngleToPulseUs(angle_deg);
  if (!servo_ready || pulse == 0U ||
      (channel == TIM_CHANNEL_2 && !servo_ch2_ready) ||
      (channel != TIM_CHANNEL_1 && channel != TIM_CHANNEL_2))
  { return HAL_ERROR; }
  if (channel == TIM_CHANNEL_1) { __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse); }
  else { __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pulse); }
  return HAL_OK;
}

bool ServoPWM_CommandMatchesAngle(uint32_t channel, uint16_t angle_deg)
{
  uint16_t pulse=ServoPWM_AngleToPulseUs(angle_deg);
  if(!servo_ready || pulse==0U ||
     (channel==TIM_CHANNEL_2 && !servo_ch2_ready) ||
     (channel!=TIM_CHANNEL_1 && channel!=TIM_CHANNEL_2)) return false;
  return (channel==TIM_CHANNEL_1 ? __HAL_TIM_GET_COMPARE(&htim1,TIM_CHANNEL_1) :
                                  __HAL_TIM_GET_COMPARE(&htim2,TIM_CHANNEL_3))==pulse;
}

static HAL_StatusTypeDef MoveSlowly(uint32_t channel, uint16_t *position,
                                  uint16_t target)
{
  while (*position != target)
  {
    HAL_StatusTypeDef result;
    uint16_t next = (*position < target) ?
        (uint16_t)(*position + 1U) : (uint16_t)(*position - 1U);
    result = ServoPWM_SetAngle(channel, next);
    if (result != HAL_OK) { return result; }
    *position = next;
    HAL_Delay(20U); /* One degree per PWM frame, about 50 degrees/second. */
  }
  return HAL_OK;
}

HAL_StatusTypeDef ServoPWM_Test270(ServoPWM_TestObserver observer)
{
  static const uint32_t channels[] = {TIM_CHANNEL_1, TIM_CHANNEL_2};
  uint32_t i;
  if (!servo_ready) { return HAL_ERROR; }
  /* Establish a known commanded starting point for both channels. */
  for (i = 0U; i < 2U; ++i)
  {
    if (ServoPWM_SetAngle(channels[i], SERVO_PWM_CENTER_DEG) != HAL_OK)
    { return HAL_ERROR; }
  }
  HAL_Delay(2000U);
  for (i = 0U; i < 2U; ++i)
  {
    uint16_t position = SERVO_PWM_CENTER_DEG, target;
    if (observer != 0) { observer(channels[i], 0U); }
    if (MoveSlowly(channels[i], &position, 0U) != HAL_OK) { return HAL_ERROR; }
    HAL_Delay(1000U);
    for (target = 45U; target <= SERVO_PWM_MAX_DEG; target += 45U)
    {
      if (observer != 0) { observer(channels[i], target); }
      if (MoveSlowly(channels[i], &position, target) != HAL_OK)
      { return HAL_ERROR; }
      HAL_Delay(1000U);
    }
    if (observer != 0) { observer(channels[i], SERVO_PWM_CENTER_DEG); }
    if (MoveSlowly(channels[i], &position, SERVO_PWM_CENTER_DEG) != HAL_OK)
    { return HAL_ERROR; }
    HAL_Delay(1000U);
  }
  return HAL_OK;
}
