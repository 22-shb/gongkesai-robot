#include "bno085_uart.h"

#include "usart.h"
#if TASK1_ROUTE_YOLO
#include "task1_board.h"
#endif

#include <stddef.h>
#include <string.h>

/* A 100 kHz full OLED refresh blocks the main loop for about 100 ms.  At a
 * 100 Hz, 19-byte RVC stream this can accumulate about 190 bytes, so retain
 * enough UART ISR data to bridge the display transaction with margin. */
#define BNO085_RX_BUFFER_SIZE (512U)
#define BNO085_RX_BUFFER_MASK (BNO085_RX_BUFFER_SIZE - 1U)

static volatile uint8_t bno085_rx_buffer[BNO085_RX_BUFFER_SIZE];
static volatile uint32_t bno085_rx_tick[BNO085_RX_BUFFER_SIZE];
static volatile uint16_t bno085_rx_head;
static volatile uint16_t bno085_rx_tail;
static uint8_t bno085_rx_byte;

static bno085_rvc_parser_t bno085_parser;
static bno085_rvc_data_t bno085_latest_data;
static uint32_t bno085_latest_tick;
static bool bno085_data_fresh;

static volatile uint32_t bno085_rx_bytes;
static volatile uint32_t bno085_rx_overflows;
static volatile uint32_t bno085_uart_errors;
static volatile uint32_t bno085_rearm_errors;

static HAL_StatusTypeDef BNO085_UART_ArmReception(void)
{
  HAL_StatusTypeDef result;

  result = HAL_UART_Receive_IT(&huart6, &bno085_rx_byte, 1U);
  if (result != HAL_OK)
  {
    bno085_rearm_errors++;
  }
  return result;
}

static void BNO085_UART_StoreByte(uint8_t byte)
{
  uint16_t next_head =
      (uint16_t)((bno085_rx_head + 1U) & BNO085_RX_BUFFER_MASK);

  if (next_head == bno085_rx_tail)
  {
    bno085_rx_overflows++;
    return;
  }

  bno085_rx_buffer[bno085_rx_head] = byte;
  bno085_rx_tick[bno085_rx_head] = HAL_GetTick();
  bno085_rx_head = next_head;
}

static bool BNO085_UART_PopByte(uint8_t *byte, uint32_t *received_tick)
{
  uint16_t tail;

  if (byte == NULL)
  {
    return false;
  }

  tail = bno085_rx_tail;
  if (tail == bno085_rx_head)
  {
    return false;
  }

  *byte = bno085_rx_buffer[tail];
  *received_tick = bno085_rx_tick[tail];
  bno085_rx_tail =
      (uint16_t)((tail + 1U) & BNO085_RX_BUFFER_MASK);
  return true;
}

HAL_StatusTypeDef BNO085_UART_Init(void)
{
  HAL_StatusTypeDef result;

  bno085_rx_head = 0U;
  bno085_rx_tail = 0U;
  bno085_rx_bytes = 0U;
  bno085_rx_overflows = 0U;
  bno085_uart_errors = 0U;
  bno085_rearm_errors = 0U;
  bno085_data_fresh = false;
  bno085_latest_tick = 0U;
  memset(&bno085_latest_data, 0, sizeof(bno085_latest_data));
  BNO085_RVC_ParserInit(&bno085_parser);

  /* USART6 uses its TX pin (PC6) as the receive pin in single-wire mode. */
  result = HAL_HalfDuplex_EnableReceiver(&huart6);
  if (result != HAL_OK)
  {
    bno085_rearm_errors++;
    return result;
  }

  return BNO085_UART_ArmReception();
}

bool BNO085_UART_Update(void)
{
  bno085_rvc_data_t data;
  uint8_t byte;
  uint32_t received_tick;
  bool received_packet = false;

  while (BNO085_UART_PopByte(&byte, &received_tick))
  {
    if (BNO085_RVC_ParserFeed(&bno085_parser, byte, &data))
    {
      bno085_latest_data = data;
      bno085_latest_tick = received_tick;
      bno085_data_fresh = true;
      received_packet = true;
    }
  }

  return received_packet;
}

bool BNO085_UART_GetLatest(bno085_rvc_data_t *data)
{
  return BNO085_UART_GetLatestWithTick(data, NULL);
}

bool BNO085_UART_GetLatestWithTick(bno085_rvc_data_t *data,
                                   uint32_t *sample_tick)
{
  if ((data == NULL) || !bno085_data_fresh)
  {
    return false;
  }

  *data = bno085_latest_data;
  if (sample_tick != NULL)
  {
    *sample_tick = bno085_latest_tick;
  }
  bno085_data_fresh = false;
  return true;
}

void BNO085_UART_GetStatus(bno085_uart_status_t *status)
{
  if (status == NULL)
  {
    return;
  }

  status->rx_bytes = bno085_rx_bytes;
  status->rx_overflows = bno085_rx_overflows;
  status->uart_errors = bno085_uart_errors;
  status->rearm_errors = bno085_rearm_errors;
  status->valid_packets = bno085_parser.valid_packets;
  status->checksum_errors = bno085_parser.checksum_errors;
  status->index_discontinuities = bno085_parser.index_discontinuities;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    bno085_rx_bytes++;
    BNO085_UART_StoreByte(bno085_rx_byte);
    (void)BNO085_UART_ArmReception();
  }
#if TASK1_ROUTE_YOLO
  else { Task1Board_RxComplete(huart); }
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    bno085_uart_errors++;
    if (huart->RxState == HAL_UART_STATE_READY)
    {
      (void)BNO085_UART_ArmReception();
    }
  }
#if TASK1_ROUTE_YOLO
  else { Task1Board_RxError(huart); }
#endif
}
