#ifndef STM32F4XX_HAL_H
#define STM32F4XX_HAL_H
#include <stdint.h>
typedef enum { HAL_OK=0U, HAL_ERROR=1U, HAL_BUSY=2U, HAL_TIMEOUT=3U } HAL_StatusTypeDef;
typedef struct {
  uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl;
} UART_InitTypeDef;
typedef struct {
  void *Instance;
  uint32_t RxState;
  UART_InitTypeDef Init;
} UART_HandleTypeDef;
#define USART6 ((void *)6)
#define UART5 ((void *)5)
#define HAL_UART_STATE_READY (0U)
#define TIM_CHANNEL_1 (0U)
#define UART_WORDLENGTH_8B (8U)
#define UART_STOPBITS_1 (1U)
#define UART_PARITY_NONE (0U)
#define UART_MODE_TX (1U)
#define UART_MODE_RX (2U)
#define UART_MODE_TX_RX (3U)
#define UART_HWCONTROL_NONE (0U)
typedef enum { GPIO_PIN_RESET=0U, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t unused; } GPIO_TypeDef;
#define GPIOA ((GPIO_TypeDef *)1)
#define GPIO_PIN_1 (0x0002U)
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state);
HAL_StatusTypeDef HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart,uint8_t *data,uint16_t len);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t delay_ms);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart,uint8_t *data,uint16_t len,uint32_t timeout_ms);
HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart,uint8_t *data,uint16_t len,uint32_t timeout_ms);
#endif
