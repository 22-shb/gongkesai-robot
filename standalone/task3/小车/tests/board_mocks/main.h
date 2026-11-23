#ifndef BOARD_MOCK_MAIN_H
#define BOARD_MOCK_MAIN_H
#include "stm32f4xx_hal.h"
typedef struct {uint32_t SR,DR;} MockRegisters;
extern MockRegisters mock_uart5;
#define UART5 (&mock_uart5)
#define USART_SR_RXNE 32U
#define USART_SR_PE 1U
#define USART_SR_FE 2U
#define USART_SR_NE 4U
#define USART_SR_ORE 8U
#define UART5_IRQn 53U
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define UART_IT_RXNE 32U
#define UART_IT_ERR 1U
#define __DMB() ((void)0)
#define __HAL_UART_ENABLE_IT(u,f) ((void)(u),(void)(f))
#define __HAL_UART_CLEAR_OREFLAG(u) ((void)(u),mock_uart5.SR=0U)
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t p);
void HAL_NVIC_SetPriority(uint32_t irq,uint32_t pre,uint32_t sub);
void HAL_NVIC_EnableIRQ(uint32_t irq);
#endif
