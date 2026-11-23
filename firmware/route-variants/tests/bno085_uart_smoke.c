#include "bno085_uart.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart6 = {.Instance = USART6,
                            .RxState = HAL_UART_STATE_READY};
static uint32_t tick;
static uint8_t *rx_byte;
static HAL_StatusTypeDef rearm_status = HAL_OK;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }
HAL_StatusTypeDef HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *huart)
{
  assert(huart == &huart6);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart,
                                     uint8_t *data, uint16_t len)
{
  assert(huart == &huart6 && len == 1U);
  rx_byte = data;
  return rearm_status;
}

static void SendPacket(uint8_t index, int16_t yaw, uint32_t received_at)
{
  uint8_t packet[BNO085_RVC_PACKET_LENGTH] = {0xAAU, 0xAAU};
  uint8_t i;
  packet[2] = index;
  packet[3] = (uint8_t)yaw;
  packet[4] = (uint8_t)((uint16_t)yaw >> 8U);
  for (i = 2U; i < 18U; i++) { packet[18] += packet[i]; }
  tick = received_at;
  for (i = 0U; i < sizeof(packet); i++)
  {
    *rx_byte = packet[i];
    HAL_UART_RxCpltCallback(&huart6);
  }
}

int main(void)
{
  bno085_rvc_data_t data;
  bno085_uart_status_t status;
  uint32_t sample_tick;
  uint8_t i;
  assert(BNO085_UART_Init() == HAL_OK);
  SendPacket(1U, 1000, 100U);
  tick = 1000U;
  assert(BNO085_UART_Update());
  assert(BNO085_UART_GetLatestWithTick(&data, &sample_tick));
  assert(sample_tick == 100U && data.yaw_cdeg == 1000);
  assert(!BNO085_UART_GetLatestWithTick(&data, &sample_tick));
  SendPacket(2U, 1100, 1010U);
  SendPacket(3U, 1200, 1020U);
  tick = 2000U;
  assert(BNO085_UART_Update());
  assert(BNO085_UART_GetLatestWithTick(&data, &sample_tick));
  assert(sample_tick == 1020U && data.yaw_cdeg == 1200);

  assert(BNO085_UART_Init() == HAL_OK);
  for (i = 0U; i < 40U; i++) { SendPacket(i, 1000, i * 10U); }
  BNO085_UART_GetStatus(&status);
  assert(status.rx_overflows > 0U);
  (void)BNO085_UART_Update();
  rearm_status = HAL_ERROR;
  HAL_UART_ErrorCallback(&huart6);
  BNO085_UART_GetStatus(&status);
  assert(status.uart_errors == 1U && status.rearm_errors == 1U);
  puts("bno085 UART timestamp/overflow tests: PASS");
  return 0;
}
