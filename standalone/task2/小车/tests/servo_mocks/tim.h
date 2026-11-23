#ifndef SERVO_MOCK_TIM_H
#define SERVO_MOCK_TIM_H
#include "stm32f4xx_hal.h"
#define TIM1 ((void *)1)
#define TIM_CHANNEL_1 (0U)
#define TIM_CHANNEL_2 (4U)
#define TIM_COUNTERMODE_UP (0U)
#define TIM_EVENTSOURCE_UPDATE (1U)
typedef struct {
  uint32_t Prescaler, Period, CounterMode, RepetitionCounter;
} TIM_Base_InitTypeDef;
typedef struct { void *Instance; TIM_Base_InitTypeDef Init; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1;
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *timer, uint32_t source);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel);
void ServoMock_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value);
#define __HAL_TIM_SET_COMPARE(timer, channel, value) \
  ServoMock_SetCompare(timer, channel, value)
#endif
