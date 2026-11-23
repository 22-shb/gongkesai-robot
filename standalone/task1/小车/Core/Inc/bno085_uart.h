#ifndef BNO085_UART_H
#define BNO085_UART_H

#include "bno085_rvc.h"
#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t rx_bytes;
  uint32_t rx_overflows;
  uint32_t uart_errors;
  uint32_t rearm_errors;
  uint32_t valid_packets;
  uint32_t checksum_errors;
  uint32_t index_discontinuities;
} bno085_uart_status_t;

HAL_StatusTypeDef BNO085_UART_Init(void);
bool BNO085_UART_Update(void);
bool BNO085_UART_GetLatest(bno085_rvc_data_t *data);
/* Latest checksum-valid packet only; sample_tick is its final byte's ISR
 * receipt tick. Delayed parsing never makes an old packet appear fresh. */
bool BNO085_UART_GetLatestWithTick(bno085_rvc_data_t *data,
                                   uint32_t *sample_tick);
void BNO085_UART_GetStatus(bno085_uart_status_t *status);
/* Forwarded by the standalone application's single HAL UART callback pair. */
void BNO085_UART_RxComplete(UART_HandleTypeDef *huart);
void BNO085_UART_RxError(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* BNO085_UART_H */
