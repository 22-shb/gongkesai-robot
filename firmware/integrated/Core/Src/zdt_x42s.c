/**
  ******************************************************************************
  * @file    zdt_x42s.c
  * @brief   ZDT X42S vendor-protocol transport and command driver
  ******************************************************************************
  */

#include "zdt_x42s.h"

#include "usart.h"

#include <stddef.h>
#include <string.h>

#define ZDT_CODE_READ_VERSION  (0x1FU)
#define ZDT_CODE_READ_OPTIONS  (0x1AU)
#define ZDT_CODE_READ_ENCODER  (0x31U)
#define ZDT_CODE_READ_POSITION (0x36U)
#define ZDT_CODE_READ_STATUS   (0x3AU)
#define ZDT_CODE_SPEED         (0xF6U)
#define ZDT_CODE_POSITION      (0xFDU)
#define ZDT_CODE_ENABLE        (0xF3U)
#define ZDT_CODE_STOP          (0xFEU)
#define ZDT_CODE_CLEAR_POS     (0x0AU)
#define ZDT_CODE_MULTI         (0xAAU)
#define ZDT_CODE_SYNC_TRIG     (0xFFU)

#define ZDT_AUX_ENABLE    (0xABU)
#define ZDT_AUX_STOP      (0x98U)
#define ZDT_AUX_CLEAR_POS (0x6DU)
#define ZDT_AUX_SYNC_TRIG (0x66U)

#define ZDT_TX_TIMEOUT_MS       (50U)
#define ZDT_RX_POLL_TIMEOUT_MS  (1U)
#define ZDT_CONTROL_REPLY_LEN   (4U)
#define ZDT_VERSION_REPLY_LEN   (7U)
#define ZDT_POSITION_REPLY_LEN  (8U)
#define ZDT_ENCODER_REPLY_LEN   (5U)
#define ZDT_STATUS_REPLY_LEN    (4U)
#define ZDT_OPTIONS_REPLY_LEN   (4U)
#define ZDT_DRAIN_LIMIT         (64U)
#define ZDT_MULTI_MAX_SUB_LEN   (250U)
#define ZDT_MULTI_FRAME_MAX_LEN (ZDT_MULTI_MAX_SUB_LEN + 5U)

static bool zdt_initialized;
static uint8_t wheel_read_retry_budget;
static bool zdt_last_tx_valid[3];
static uint32_t zdt_last_tx_tick[3];

static bool ZDT_BusIsValid(zdt_bus_t bus)
{
  return (bus == ZDT_BUS_RIGHT) || (bus == ZDT_BUS_LEFT) ||
         (bus == ZDT_BUS_ARM);
}

static bool ZDT_DirIsValid(zdt_dir_t dir)
{
  return (dir == ZDT_DIR_CW) || (dir == ZDT_DIR_CCW);
}

static bool ZDT_SyncIsValid(zdt_sync_t sync)
{
  return (sync == ZDT_SYNC_NOW) || (sync == ZDT_SYNC_CACHE);
}

static bool ZDT_MoveModeIsValid(zdt_move_mode_t mode)
{
  return (mode == ZDT_MOVE_REL_LAST) || (mode == ZDT_MOVE_ABS_ZERO) ||
         (mode == ZDT_MOVE_REL_NOW);
}

static UART_HandleTypeDef *ZDT_GetUart(zdt_bus_t bus)
{
  if (bus == ZDT_BUS_RIGHT)
  {
    return &huart2;
  }
  if (bus == ZDT_BUS_LEFT)
  {
    return &huart3;
  }
  if (bus == ZDT_BUS_ARM)
  {
    return &huart4;
  }
  return NULL;
}

static uint8_t ZDT_Checksum(const uint8_t *frame, uint16_t len)
{
#if (ZDT_CHECKSUM_MODE == ZDT_CHECKSUM_XOR)
  uint8_t checksum = 0U;
  uint16_t index;

  for (index = 0U; index < len; index++)
  {
    checksum = (uint8_t)(checksum ^ frame[index]);
  }
  return checksum;
#else
  (void)frame;
  (void)len;
  return 0x6BU;
#endif
}

static uint16_t ZDT_AppendU16(uint8_t *buf, uint16_t offset, uint16_t value)
{
  buf[offset] = (uint8_t)(value >> 8U);
  buf[offset + 1U] = (uint8_t)(value & 0xFFU);
  return (uint16_t)(offset + 2U);
}

static uint16_t ZDT_AppendU32(uint8_t *buf, uint16_t offset, uint32_t value)
{
  buf[offset] = (uint8_t)(value >> 24U);
  buf[offset + 1U] = (uint8_t)((value >> 16U) & 0xFFU);
  buf[offset + 2U] = (uint8_t)((value >> 8U) & 0xFFU);
  buf[offset + 3U] = (uint8_t)(value & 0xFFU);
  return (uint16_t)(offset + 4U);
}

static uint32_t ZDT_ReadU32(const uint8_t *buf)
{
  return ((uint32_t)buf[0] << 24U) | ((uint32_t)buf[1] << 16U) |
         ((uint32_t)buf[2] << 8U) | (uint32_t)buf[3];
}

static void ZDT_WaitForFrameGap(zdt_bus_t bus)
{
  uint8_t index = (uint8_t)bus;

  if (zdt_last_tx_valid[index])
  {
    uint32_t elapsed = HAL_GetTick() - zdt_last_tx_tick[index];
    if (elapsed < ZDT_FRAME_GAP_MS)
    {
      HAL_Delay(ZDT_FRAME_GAP_MS - elapsed);
    }
  }
}

static HAL_StatusTypeDef ZDT_Transmit(zdt_bus_t bus, const uint8_t *frame,
                                      uint16_t len)
{
  UART_HandleTypeDef *huart;
  HAL_StatusTypeDef result;
  uint8_t index;

  if (!zdt_initialized || !ZDT_BusIsValid(bus) || (frame == NULL) ||
      (len == 0U))
  {
    return HAL_ERROR;
  }

  huart = ZDT_GetUart(bus);
  if ((huart == NULL) || (huart->Instance == NULL))
  {
    return HAL_ERROR;
  }

  ZDT_WaitForFrameGap(bus);
  result = HAL_UART_Transmit(huart, (uint8_t *)frame, len,
                             ZDT_TX_TIMEOUT_MS);
  index = (uint8_t)bus;
  zdt_last_tx_tick[index] = HAL_GetTick();
  zdt_last_tx_valid[index] = true;
  return result;
}

static HAL_StatusTypeDef ZDT_ReceiveFrame(zdt_bus_t bus, uint8_t addr,
                                          uint8_t expected_code,
                                          uint8_t *frame, uint8_t frame_len,
                                          uint32_t timeout_ms)
{
  UART_HandleTypeDef *huart;
  HAL_StatusTypeDef receive_status;
  uint32_t start;
  uint8_t byte;
  uint8_t received = 0U;
  bool saw_bad_frame = false;

  if (!zdt_initialized || !ZDT_BusIsValid(bus) || (addr == 0U) ||
      (frame == NULL) || (frame_len < 3U) || (timeout_ms == 0U))
  {
    return HAL_ERROR;
  }

  huart = ZDT_GetUart(bus);
  if ((huart == NULL) || (huart->Instance == NULL))
  {
    return HAL_ERROR;
  }
  start = HAL_GetTick();

  while ((HAL_GetTick() - start) < timeout_ms)
  {
    receive_status = HAL_UART_Receive(huart, &byte, 1U,
                                      ZDT_RX_POLL_TIMEOUT_MS);
    if (receive_status == HAL_TIMEOUT)
    {
      continue;
    }
    if (receive_status != HAL_OK)
    {
      saw_bad_frame = true;
      received = 0U;
      continue;
    }

    if (received == 0U)
    {
      if (byte == addr)
      {
        frame[0] = byte;
        received = 1U;
      }
      continue;
    }

    if (received == 1U)
    {
      if (byte == expected_code)
      {
        frame[1] = byte;
        received = 2U;
      }
      else
      {
        received = (byte == addr) ? 1U : 0U;
        if (received == 1U)
        {
          frame[0] = byte;
        }
      }
      continue;
    }

    frame[received] = byte;
    received++;

    if (received == frame_len)
    {
      if (frame[frame_len - 1U] ==
          ZDT_Checksum(frame, (uint16_t)(frame_len - 1U)))
      {
        return HAL_OK;
      }

      saw_bad_frame = true;
      received = (byte == addr) ? 1U : 0U;
      if (received == 1U)
      {
        frame[0] = byte;
      }
    }
  }

  return saw_bad_frame ? HAL_ERROR : HAL_TIMEOUT;
}

static uint8_t ZDT_BuildPositionFrame(uint8_t *buf, uint8_t addr,
                                      zdt_dir_t dir, uint16_t accel_rpms,
                                      uint16_t decel_rpms,
                                      uint16_t max_speed_drpm,
                                      uint32_t position_ddeg,
                                      zdt_move_mode_t mode, zdt_sync_t sync)
{
  uint16_t n = 0U;

  if ((buf == NULL) || !ZDT_DirIsValid(dir) ||
      !ZDT_SpeedIsValid(max_speed_drpm) || !ZDT_MoveModeIsValid(mode) ||
      !ZDT_SyncIsValid(sync))
  {
    return 0U;
  }

  buf[n++] = addr;
  buf[n++] = ZDT_CODE_POSITION;
  buf[n++] = (uint8_t)dir;
  n = ZDT_AppendU16(buf, n, accel_rpms);
  n = ZDT_AppendU16(buf, n, decel_rpms);
  n = ZDT_AppendU16(buf, n, max_speed_drpm);
  n = ZDT_AppendU32(buf, n, position_ddeg);
  buf[n++] = (uint8_t)mode;
  buf[n++] = (uint8_t)sync;
  buf[n] = ZDT_Checksum(buf, n);
  n++;
  return (uint8_t)n;
}

HAL_StatusTypeDef ZDT_Init(void)
{
  if ((huart2.Instance == NULL) || (huart3.Instance == NULL))
  {
    zdt_initialized = false;
    return HAL_ERROR;
  }

  zdt_last_tx_valid[0] = false;
  zdt_last_tx_valid[1] = false;
  zdt_last_tx_valid[2] = false;
  zdt_last_tx_tick[0] = 0U;
  zdt_last_tx_tick[1] = 0U;
  zdt_last_tx_tick[2] = 0U;
  zdt_initialized = true;
  ZDT_DrainRx(ZDT_BUS_RIGHT);
  ZDT_DrainRx(ZDT_BUS_LEFT);
  return HAL_OK;
}

uint8_t ZDT_BuildSpeedFrame(uint8_t *buf, uint8_t addr, zdt_dir_t dir,
                            uint16_t accel_rpms, uint16_t speed_drpm,
                            zdt_sync_t sync)
{
  uint16_t n = 0U;

  if ((buf == NULL) || !ZDT_DirIsValid(dir) ||
      !ZDT_SpeedIsValid(speed_drpm) || !ZDT_SyncIsValid(sync))
  {
    return 0U;
  }

  buf[n++] = addr;
  buf[n++] = ZDT_CODE_SPEED;
  buf[n++] = (uint8_t)dir;
  n = ZDT_AppendU16(buf, n, accel_rpms);
  n = ZDT_AppendU16(buf, n, speed_drpm);
  buf[n++] = (uint8_t)sync;
  buf[n] = ZDT_Checksum(buf, n);
  n++;
  return (uint8_t)n;
}

uint8_t ZDT_BuildEmmPositionFrame(uint8_t *buf, uint8_t addr,
                                  zdt_dir_t dir, uint16_t speed_rpm,
                                  uint8_t accel_grade,
                                  uint32_t pulse_count,
                                  zdt_move_mode_t mode,
                                  zdt_sync_t sync)
{
  uint16_t n = 0U;

  if ((buf == NULL) || !ZDT_DirIsValid(dir) || (speed_rpm > 3000U) ||
      !ZDT_MoveModeIsValid(mode) || !ZDT_SyncIsValid(sync))
  {
    return 0U;
  }

  buf[n++] = addr;
  buf[n++] = ZDT_CODE_POSITION;
  buf[n++] = (uint8_t)dir;
  n = ZDT_AppendU16(buf, n, speed_rpm);
  buf[n++] = accel_grade;
  n = ZDT_AppendU32(buf, n, pulse_count);
  buf[n++] = (uint8_t)mode;
  buf[n++] = (uint8_t)sync;
  buf[n] = ZDT_Checksum(buf, n);
  n++;
  return (uint8_t)n;
}

uint8_t ZDT_BuildEmmSpeedFrame(uint8_t *buf, uint8_t addr,
                               zdt_dir_t dir, uint16_t speed_rpm,
                               uint8_t accel_grade, zdt_sync_t sync)
{
  uint16_t n = 0U;

  if ((buf == NULL) || !ZDT_DirIsValid(dir) || (speed_rpm > 3000U) ||
      !ZDT_SyncIsValid(sync))
  {
    return 0U;
  }

  buf[n++] = addr;
  buf[n++] = ZDT_CODE_SPEED;
  buf[n++] = (uint8_t)dir;
  n = ZDT_AppendU16(buf, n, speed_rpm);
  buf[n++] = accel_grade;
  buf[n++] = (uint8_t)sync;
  buf[n] = ZDT_Checksum(buf, n);
  n++;
  return (uint8_t)n;
}

HAL_StatusTypeDef ZDT_SetSpeed(zdt_bus_t bus, uint8_t addr, zdt_dir_t dir,
                               uint16_t accel_rpms, uint16_t speed_drpm,
                               zdt_sync_t sync)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  uint8_t len;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  len = ZDT_BuildSpeedFrame(frame, addr, dir, accel_rpms, speed_drpm, sync);
  return (len == 0U) ? HAL_ERROR : ZDT_Transmit(bus, frame, len);
}

HAL_StatusTypeDef ZDT_SetSpeedEmm(zdt_bus_t bus, uint8_t addr,
                                  zdt_dir_t dir, uint16_t speed_rpm,
                                  uint8_t accel_grade, zdt_sync_t sync)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  uint8_t len;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  len = ZDT_BuildEmmSpeedFrame(frame, addr, dir, speed_rpm, accel_grade,
                               sync);
  return (len == 0U) ? HAL_ERROR : ZDT_Transmit(bus, frame, len);
}

HAL_StatusTypeDef ZDT_MovePosition(zdt_bus_t bus, uint8_t addr, zdt_dir_t dir,
                                   uint16_t accel_rpms,
                                   uint16_t decel_rpms,
                                   uint16_t max_speed_drpm,
                                   uint32_t position_ddeg,
                                   zdt_move_mode_t mode, zdt_sync_t sync)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  uint8_t len;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  len = ZDT_BuildPositionFrame(frame, addr, dir, accel_rpms, decel_rpms,
                               max_speed_drpm, position_ddeg, mode, sync);
  return (len == 0U) ? HAL_ERROR : ZDT_Transmit(bus, frame, len);
}

HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus, uint8_t addr,
                                      zdt_dir_t dir, uint16_t speed_rpm,
                                      uint8_t accel_grade,
                                      uint32_t pulse_count,
                                      zdt_move_mode_t mode,
                                      zdt_sync_t sync)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  uint8_t len;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  len = ZDT_BuildEmmPositionFrame(frame, addr, dir, speed_rpm, accel_grade,
                                  pulse_count, mode, sync);
  return (len == 0U) ? HAL_ERROR : ZDT_Transmit(bus, frame, len);
}

HAL_StatusTypeDef ZDT_Enable(zdt_bus_t bus, uint8_t addr, bool enable,
                             zdt_sync_t sync)
{
  uint8_t frame[6];
  uint16_t n = 0U;

  if (!ZDT_BusIsValid(bus) || !ZDT_SyncIsValid(sync))
  {
    return HAL_ERROR;
  }
  frame[n++] = addr;
  frame[n++] = ZDT_CODE_ENABLE;
  frame[n++] = ZDT_AUX_ENABLE;
  frame[n++] = enable ? 1U : 0U;
  frame[n++] = (uint8_t)sync;
  frame[n] = ZDT_Checksum(frame, n);
  n++;
  return ZDT_Transmit(bus, frame, n);
}

HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus, uint8_t addr, zdt_sync_t sync)
{
  uint8_t frame[5];
  uint16_t n = 0U;

  if (!ZDT_BusIsValid(bus) || !ZDT_SyncIsValid(sync))
  {
    return HAL_ERROR;
  }
  frame[n++] = addr;
  frame[n++] = ZDT_CODE_STOP;
  frame[n++] = ZDT_AUX_STOP;
  frame[n++] = (uint8_t)sync;
  frame[n] = ZDT_Checksum(frame, n);
  n++;
  return ZDT_Transmit(bus, frame, n);
}

HAL_StatusTypeDef ZDT_ClearPosition(zdt_bus_t bus, uint8_t addr)
{
  uint8_t frame[4];
  uint16_t n = 0U;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  frame[n++] = addr;
  frame[n++] = ZDT_CODE_CLEAR_POS;
  frame[n++] = ZDT_AUX_CLEAR_POS;
  frame[n] = ZDT_Checksum(frame, n);
  n++;
  return ZDT_Transmit(bus, frame, n);
}

HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus)
{
  uint8_t frame[4];
  uint16_t n = 0U;

  if (!ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }
  frame[n++] = 0U;
  frame[n++] = ZDT_CODE_SYNC_TRIG;
  frame[n++] = ZDT_AUX_SYNC_TRIG;
  frame[n] = ZDT_Checksum(frame, n);
  n++;
  return ZDT_Transmit(bus, frame, n);
}

void ZDT_DrainRx(zdt_bus_t bus)
{
  UART_HandleTypeDef *huart;
  uint8_t byte;
  uint32_t attempts;

  if (!zdt_initialized || !ZDT_BusIsValid(bus))
  {
    return;
  }
  huart = ZDT_GetUart(bus);
  if ((huart == NULL) || (huart->Instance == NULL))
  {
    return;
  }
  for (attempts = 0U; attempts < ZDT_DRAIN_LIMIT; attempts++)
  {
    HAL_StatusTypeDef status =
        HAL_UART_Receive(huart, &byte, 1U, ZDT_RX_POLL_TIMEOUT_MS);
    if (status == HAL_TIMEOUT)
    {
      break;
    }
  }
}

HAL_StatusTypeDef ZDT_WaitReply(zdt_bus_t bus, uint8_t addr,
                                uint8_t expected_code, uint8_t *reply_code,
                                uint32_t timeout_ms)
{
  uint8_t frame[ZDT_CONTROL_REPLY_LEN];
  HAL_StatusTypeDef status;

  if (reply_code == NULL)
  {
    return HAL_ERROR;
  }
  status = ZDT_ReceiveFrame(bus, addr, expected_code, frame,
                            ZDT_CONTROL_REPLY_LEN, timeout_ms);
  if (status == HAL_OK)
  {
    *reply_code = frame[2];
  }
  return status;
}

HAL_StatusTypeDef ZDT_ReadVersion(zdt_bus_t bus, uint8_t addr,
                                  zdt_version_t *version,
                                  uint32_t timeout_ms)
{
  uint8_t request[3];
  uint8_t response[ZDT_VERSION_REPLY_LEN];
  HAL_StatusTypeDef status;

  if (!zdt_initialized || (version == NULL) || (addr == 0U) ||
      !ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }

  ZDT_DrainRx(bus);
  request[0] = addr;
  request[1] = ZDT_CODE_READ_VERSION;
  request[2] = ZDT_Checksum(request, 2U);
  status = ZDT_Transmit(bus, request, sizeof(request));
  if (status != HAL_OK)
  {
    return status;
  }

  status = ZDT_ReceiveFrame(bus, addr, ZDT_CODE_READ_VERSION, response,
                            ZDT_VERSION_REPLY_LEN, timeout_ms);
  if (status != HAL_OK)
  {
    return status;
  }

  version->firmware_version =
      (uint16_t)(((uint16_t)response[2] << 8U) | response[3]);
  version->hardware_series = (uint8_t)(response[4] >> 4U);
  version->hardware_type = (uint8_t)(response[4] & 0x0FU);
  version->hardware_version = response[5];
  return HAL_OK;
}

void ZDT_SetWheelReadRetryBudget(uint8_t retries)
{
  wheel_read_retry_budget = retries;
}

static HAL_StatusTypeDef ZDT_ReadFeedbackFrame(zdt_bus_t bus, uint8_t addr,
    uint8_t code, uint8_t *response, uint16_t length, uint32_t timeout_ms)
{
  uint8_t request[3] = {addr, code, 0U};
  HAL_StatusTypeDef status;
  request[2] = ZDT_Checksum(request, 2U);
  for (;;)
  {
    ZDT_DrainRx(bus);
    status = ZDT_Transmit(bus, request, sizeof(request));
    if (status != HAL_OK) return status;
    status = ZDT_ReceiveFrame(bus, addr, code, response, length, timeout_ms);
    if (status == HAL_OK || wheel_read_retry_budget == 0U || bus == ZDT_BUS_ARM)
      return status;
    wheel_read_retry_budget--;
  }
}

HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus, uint8_t addr,
                                   int64_t *position_ddeg,
                                   uint32_t timeout_ms)
{
  uint8_t response[ZDT_POSITION_REPLY_LEN];
  uint32_t magnitude;
  HAL_StatusTypeDef status;

  if (!zdt_initialized || (position_ddeg == NULL) || (addr == 0U) ||
      !ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }

  status = ZDT_ReadFeedbackFrame(bus, addr, ZDT_CODE_READ_POSITION, response,
                                  ZDT_POSITION_REPLY_LEN, timeout_ms);
  if (status != HAL_OK)
  {
    return status;
  }
  if (response[2] > 1U)
  {
    return HAL_ERROR;
  }

  magnitude = ZDT_ReadU32(&response[3]);
  *position_ddeg = (response[2] == 0U) ? (int64_t)magnitude
                                       : -(int64_t)magnitude;
  return HAL_OK;
}

HAL_StatusTypeDef ZDT_ReadEncoder(zdt_bus_t bus, uint8_t addr,
                                  uint16_t *encoder, uint32_t timeout_ms)
{
  uint8_t request[3];
  uint8_t response[ZDT_ENCODER_REPLY_LEN];
  HAL_StatusTypeDef status;

  if (!zdt_initialized || !ZDT_BusIsValid(bus) || (addr == 0U) ||
      (encoder == NULL) || (timeout_ms == 0U))
  {
    return HAL_ERROR;
  }
  ZDT_DrainRx(bus);
  request[0] = addr;
  request[1] = ZDT_CODE_READ_ENCODER;
  request[2] = ZDT_Checksum(request, 2U);
  status = ZDT_Transmit(bus, request, sizeof(request));
  if (status != HAL_OK)
  {
    return status;
  }
  status = ZDT_ReceiveFrame(bus, addr, ZDT_CODE_READ_ENCODER, response,
                            sizeof(response), timeout_ms);
  if (status == HAL_OK)
  {
    *encoder = (uint16_t)(((uint16_t)response[2] << 8U) | response[3]);
  }
  return status;
}

HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus, uint8_t addr,
                                      uint8_t *flags,
                                      uint32_t timeout_ms)
{
  uint8_t response[ZDT_STATUS_REPLY_LEN];
  HAL_StatusTypeDef status;

  if (!zdt_initialized || (flags == NULL) || (addr == 0U) ||
      !ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }

  status = ZDT_ReadFeedbackFrame(bus, addr, ZDT_CODE_READ_STATUS, response,
                                  ZDT_STATUS_REPLY_LEN, timeout_ms);
  if (status == HAL_OK)
  {
    *flags = response[2];
  }
  return status;
}

HAL_StatusTypeDef ZDT_ReadOptionFlags(zdt_bus_t bus, uint8_t addr,
                                      uint8_t *flags,
                                      uint32_t timeout_ms)
{
  uint8_t request[3];
  uint8_t response[ZDT_OPTIONS_REPLY_LEN];
  HAL_StatusTypeDef status;

  if (!zdt_initialized || (flags == NULL) || (addr == 0U) ||
      !ZDT_BusIsValid(bus))
  {
    return HAL_ERROR;
  }

  ZDT_DrainRx(bus);
  request[0] = addr;
  request[1] = ZDT_CODE_READ_OPTIONS;
  request[2] = ZDT_Checksum(request, 2U);
  status = ZDT_Transmit(bus, request, sizeof(request));
  if (status != HAL_OK)
  {
    return status;
  }

  status = ZDT_ReceiveFrame(bus, addr, ZDT_CODE_READ_OPTIONS, response,
                            ZDT_OPTIONS_REPLY_LEN, timeout_ms);
  if (status == HAL_OK)
  {
    *flags = response[2];
  }
  return status;
}

bool ZDT_WheelGetBusAddr(zdt_wheel_t wheel, zdt_bus_t *bus, uint8_t *addr)
{
  if ((bus == NULL) || (addr == NULL))
  {
    return false;
  }

  switch (wheel)
  {
    case ZDT_WHEEL_LF:
      /* New chassis: left front is motor 2, left rear is motor 1.
       * Central mapping applies to commands AND position/status feedback. */
      *bus = ZDT_BUS_LEFT;
      *addr = ZDT_MOTOR_ADDR_LF;
      return true;

    case ZDT_WHEEL_LR:
      *bus = ZDT_BUS_LEFT;
      *addr = ZDT_MOTOR_ADDR_LR;
      return true;

    case ZDT_WHEEL_RF:
      *bus = ZDT_BUS_RIGHT;
      *addr = ZDT_MOTOR_ADDR_RF;
      return true;

    case ZDT_WHEEL_RR:
      *bus = ZDT_BUS_RIGHT;
      *addr = ZDT_MOTOR_ADDR_RR;
      return true;

    default:
      return false;
  }
}

HAL_StatusTypeDef ZDT_WheelEnable(zdt_wheel_t wheel, bool enable)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_Enable(bus, addr, enable, ZDT_SYNC_NOW);
}

HAL_StatusTypeDef ZDT_WheelSetSpeed(zdt_wheel_t wheel, zdt_dir_t dir,
                                    uint16_t accel_rpms,
                                    uint16_t speed_drpm)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_SetSpeed(bus, addr, dir, accel_rpms, speed_drpm,
                      ZDT_SYNC_NOW);
}

HAL_StatusTypeDef ZDT_WheelSetSpeedEmm(zdt_wheel_t wheel, zdt_dir_t dir,
                                       uint16_t speed_rpm,
                                       uint8_t accel_grade)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_SetSpeedEmm(bus, addr, dir, speed_rpm, accel_grade,
                         ZDT_SYNC_NOW);
}

HAL_StatusTypeDef ZDT_WheelMovePosition(zdt_wheel_t wheel, zdt_dir_t dir,
                                        uint16_t accel_rpms,
                                        uint16_t decel_rpms,
                                        uint16_t max_speed_drpm,
                                        uint32_t position_ddeg,
                                        zdt_move_mode_t mode)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_MovePosition(bus, addr, dir, accel_rpms, decel_rpms,
                          max_speed_drpm, position_ddeg, mode,
                          ZDT_SYNC_NOW);
}

HAL_StatusTypeDef ZDT_WheelMovePositionEmm(zdt_wheel_t wheel,
                                           zdt_dir_t dir,
                                           uint16_t speed_rpm,
                                           uint8_t accel_grade,
                                           uint32_t pulse_count,
                                           zdt_move_mode_t mode)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_MovePositionEmm(bus, addr, dir, speed_rpm, accel_grade,
                             pulse_count, mode, ZDT_SYNC_NOW);
}

static zdt_dir_t ZDT_ChassisForwardDirection(zdt_wheel_t wheel)
{
  /* Right-side motors are installed opposite to the left-side motors. */
  return ((wheel == ZDT_WHEEL_RF) || (wheel == ZDT_WHEEL_RR)) ?
         ZDT_DIR_CCW : ZDT_DIR_CW;
}

static HAL_StatusTypeDef ZDT_ChassisTriggerBothBuses(void)
{
  HAL_StatusTypeDef left_status = ZDT_TriggerSync(ZDT_BUS_LEFT);
  HAL_StatusTypeDef right_status = ZDT_TriggerSync(ZDT_BUS_RIGHT);

  return (left_status == HAL_OK) ? right_status : left_status;
}

HAL_StatusTypeDef ZDT_ChassisEnable(bool enable)
{
  zdt_wheel_t wheel;

  for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
       wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
  {
    HAL_StatusTypeDef status = ZDT_WheelEnable(wheel, enable);
    if (status != HAL_OK)
    {
      return status;
    }
    HAL_Delay(20U);
  }
  return HAL_OK;
}

HAL_StatusTypeDef ZDT_ChassisForwardSpeedEmm(uint16_t speed_rpm,
                                              uint8_t accel_grade)
{
  zdt_wheel_t wheel;

  if (speed_rpm == 0U)
  {
    return HAL_ERROR;
  }
  for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
       wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
  {
    zdt_bus_t bus;
    uint8_t addr;
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
    {
      return HAL_ERROR;
    }
    status = ZDT_SetSpeedEmm(bus, addr, ZDT_ChassisForwardDirection(wheel),
                             speed_rpm, accel_grade, ZDT_SYNC_CACHE);
    if (status != HAL_OK)
    {
      return status;
    }
    HAL_Delay(10U);
  }
  return ZDT_ChassisTriggerBothBuses();
}

HAL_StatusTypeDef ZDT_ChassisForwardPositionEmm(uint16_t speed_rpm,
                                                 uint8_t accel_grade,
                                                 uint32_t pulse_count)
{
  zdt_wheel_t wheel;

  if ((speed_rpm == 0U) || (pulse_count == 0U))
  {
    return HAL_ERROR;
  }
  for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
       wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
  {
    zdt_bus_t bus;
    uint8_t addr;
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
    {
      return HAL_ERROR;
    }
    status = ZDT_MovePositionEmm(bus, addr,
                                 ZDT_ChassisForwardDirection(wheel),
                                 speed_rpm, accel_grade, pulse_count,
                                 ZDT_MOVE_REL_NOW, ZDT_SYNC_CACHE);
    if (status != HAL_OK)
    {
      return status;
    }
    HAL_Delay(10U);
  }
  return ZDT_ChassisTriggerBothBuses();
}

HAL_StatusTypeDef ZDT_ChassisStop(void)
{
  zdt_wheel_t wheel;
  HAL_StatusTypeDef first_failure = HAL_OK;

  for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
       wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
  {
    zdt_bus_t bus;
    uint8_t addr;
    HAL_StatusTypeDef status;

    if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
    {
      if (first_failure == HAL_OK)
      {
        first_failure = HAL_ERROR;
      }
      continue;
    }
    status = ZDT_Stop(bus, addr, ZDT_SYNC_CACHE);
    if ((status != HAL_OK) && (first_failure == HAL_OK))
    {
      first_failure = status;
    }
    HAL_Delay(10U);
  }
  {
    HAL_StatusTypeDef trigger_status = ZDT_ChassisTriggerBothBuses();
    return (first_failure != HAL_OK) ? first_failure : trigger_status;
  }
}

HAL_StatusTypeDef ZDT_WheelStop(zdt_wheel_t wheel)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_Stop(bus, addr, ZDT_SYNC_NOW);
}

HAL_StatusTypeDef ZDT_WheelReadPosition(zdt_wheel_t wheel,
                                        int64_t *position_ddeg,
                                        uint32_t timeout_ms)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_ReadPosition(bus, addr, position_ddeg, timeout_ms);
}

HAL_StatusTypeDef ZDT_WheelReadStatusFlags(zdt_wheel_t wheel,
                                           uint8_t *flags,
                                           uint32_t timeout_ms)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_ReadStatusFlags(bus, addr, flags, timeout_ms);
}

HAL_StatusTypeDef ZDT_WheelReadOptionFlags(zdt_wheel_t wheel,
                                           uint8_t *flags,
                                           uint32_t timeout_ms)
{
  zdt_bus_t bus;
  uint8_t addr;

  if (!ZDT_WheelGetBusAddr(wheel, &bus, &addr))
  {
    return HAL_ERROR;
  }
  return ZDT_ReadOptionFlags(bus, addr, flags, timeout_ms);
}

HAL_StatusTypeDef ZDT_SendMulti(zdt_bus_t bus, const uint8_t *sub_frames,
                                uint16_t total_len)
{
  uint8_t frame[ZDT_MULTI_FRAME_MAX_LEN];
  uint16_t n = 0U;
  uint16_t total;

  if (!ZDT_BusIsValid(bus) || (sub_frames == NULL) || (total_len == 0U) ||
      (total_len > ZDT_MULTI_MAX_SUB_LEN))
  {
    return HAL_ERROR;
  }

  total = (uint16_t)(total_len + 5U);
  frame[n++] = 0U;
  frame[n++] = ZDT_CODE_MULTI;
  n = ZDT_AppendU16(frame, n, total);
  memcpy(&frame[n], sub_frames, total_len);
  n = (uint16_t)(n + total_len);
  frame[n] = ZDT_Checksum(frame, n);
  n++;
  return ZDT_Transmit(bus, frame, n);
}
