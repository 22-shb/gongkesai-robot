#include "servo_pwm.h"
#include "tim.h"
#include <assert.h>
#include <stdio.h>
TIM_HandleTypeDef htim1;
static uint32_t pulse[2],starts,updates;static int fail_update;
void mock_compare(TIM_HandleTypeDef *h,uint32_t ch,uint32_t p)
{assert(h==&htim1);pulse[ch==TIM_CHANNEL_1?0:1]=p;}
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *c,uint32_t *latency)
{c->APB2CLKDivider=2U;*latency=5U;}
uint32_t HAL_RCC_GetPCLK2Freq(void){return 84000000U;}
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *h,uint32_t event)
{assert(h==&htim1 && event==TIM_EVENTSOURCE_UPDATE && pulse[0]==1167U);++updates;return fail_update?HAL_ERROR:HAL_OK;}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,uint32_t ch)
{assert(h==&htim1 && updates && pulse[0]==1167U);if(ch==TIM_CHANNEL_2){assert(pulse[1]==1167U);}else assert(ch==TIM_CHANNEL_1);++starts;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h,uint32_t ch)
{(void)h;(void)ch;return HAL_OK;}
void HAL_Delay(uint32_t ms){(void)ms;}
int main(void)
{
  htim1.Instance=TIM1;htim1.Init.Prescaler=167U;htim1.Init.Period=19999U;
  htim1.Init.CounterMode=TIM_COUNTERMODE_UP;htim1.Init.RepetitionCounter=0U;
  assert(ServoPWM_AngleToPulseUs(90U)==1167U);
  assert(ServoPWM_InitCh1AtAngle(90U)==HAL_OK && starts==1U && updates==1U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2,90U)==HAL_ERROR);
  assert(ServoPWM_InitCh1AtAngle(271U)==HAL_ERROR && starts==1U);
  htim1.Init.Prescaler=166U;assert(ServoPWM_InitCh1AtAngle(90U)==HAL_ERROR && starts==1U);
  htim1.Init.Prescaler=167U;fail_update=1;
  assert(ServoPWM_InitCh1AtAngle(90U)==HAL_ERROR && starts==1U);
  fail_update=0;
  assert(ServoPWM_InitAtAngles(90U,90U)==HAL_OK && starts==3U && updates==3U);
  assert(ServoPWM_SetAngle(TIM_CHANNEL_2,0U)==HAL_OK && pulse[1]==500U && pulse[0]==1167U);
  puts("PASS servo PWM: CH1-only and dual startup at 90 degrees, CH2 closes at 0 degrees, CH1 holds");
  return 0;
}
