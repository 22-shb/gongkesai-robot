#ifndef SERVO_MOCK_HAL_H
#define SERVO_MOCK_HAL_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct {uint32_t APB2CLKDivider;} RCC_ClkInitTypeDef;
typedef struct {uint32_t Prescaler,Period,CounterMode,RepetitionCounter;} TIM_Base_InitTypeDef;
typedef struct {void *Instance;TIM_Base_InitTypeDef Init;} TIM_HandleTypeDef;
#define TIM1 ((void *)1)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_COUNTERMODE_UP 0U
#define RCC_HCLK_DIV1 1U
#define TIM_EVENTSOURCE_UPDATE 1U
void mock_compare(TIM_HandleTypeDef *,uint32_t,uint32_t);
#define __HAL_TIM_SET_COMPARE(h,c,p) mock_compare((h),(c),(p))
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *,uint32_t *);
uint32_t HAL_RCC_GetPCLK2Freq(void);
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *,uint32_t);
void HAL_Delay(uint32_t);
#endif
