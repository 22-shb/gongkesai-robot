#ifndef SERVO_MOCK_HAL_H
#define SERVO_MOCK_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t APB2CLKDivider; } RCC_ClkInitTypeDef;
#define RCC_HCLK_DIV1 (1U)
#define RCC_HCLK_DIV2 (2U)
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clocks, uint32_t *latency);
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_Delay(uint32_t ms);
#endif
