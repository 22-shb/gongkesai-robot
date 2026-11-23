#include "zdt_x42s.h"
#include "chassis_motion.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2 = {.Instance = (void *)2};
UART_HandleTypeDef huart3 = {.Instance = (void *)3};
UART_HandleTypeDef huart4 = {.Instance = (void *)4};

static uint32_t mock_tick;
static uint8_t last_tx[64];
static uint16_t last_tx_len;
static uint32_t tx_count;
static uint8_t tx_log[16][64];
static uint16_t tx_log_len[16];
static void *tx_uart[16];
static uint8_t rx_data[64];
static uint16_t rx_len;
static uint16_t rx_index;
static bool response_pending;
static bool delayed_with_response_pending;
static bool corrupt_next_response;
static bool drop_next_status_reply;
static uint32_t fail_transmit_number;
static uint8_t status_reply_flags;
static int64_t position_reply_units[4];

static int Mock_WheelIndex(const UART_HandleTypeDef *huart, uint8_t addr)
{
  if ((huart->Instance == huart3.Instance) && (addr >= 1U) && (addr <= 2U))
  {
    /* New chassis: physical left front = 2, left rear = 1. */
    return (addr == 2U) ? 0 : 1;
  }
  if ((huart->Instance == huart2.Instance) && (addr >= 3U) && (addr <= 4U))
  {
    return (int)addr - 1;
  }
  return -1;
}

static void Mock_Reset(void)
{
  mock_tick = 0U;
  last_tx_len = 0U;
  tx_count = 0U;
  rx_len = 0U;
  rx_index = 0U;
  response_pending = false;
  delayed_with_response_pending = false;
  corrupt_next_response = false;
  drop_next_status_reply = false;
  fail_transmit_number = 0U;
  status_reply_flags = ZDT_STATUS_ENABLED;
  position_reply_units[0] = position_reply_units[1] = 1234;
  position_reply_units[2] = position_reply_units[3] = 1234;
  (void)memset(last_tx, 0, sizeof(last_tx));
  (void)memset(tx_log, 0, sizeof(tx_log));
  (void)memset(tx_log_len, 0, sizeof(tx_log_len));
  (void)memset(rx_data, 0, sizeof(rx_data));
}

static void Mock_QueueResponse(const uint8_t *data, uint16_t len)
{
  assert(len <= sizeof(rx_data));
  (void)memcpy(rx_data, data, len);
  rx_len = len;
  rx_index = 0U;
  response_pending = true;
  if (corrupt_next_response)
  {
    rx_data[len - 1U] ^= 0x01U;
    corrupt_next_response = false;
  }
}

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

void HAL_Delay(uint32_t delay_ms)
{
  if (response_pending)
  {
    delayed_with_response_pending = true;
  }
  mock_tick += delay_ms;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data,
                                    uint16_t len, uint32_t timeout_ms)
{
  uint8_t response[8];

  (void)huart;
  (void)timeout_ms;
  assert(len <= sizeof(last_tx));
  (void)memcpy(last_tx, data, len);
  last_tx_len = len;
  if (tx_count < 16U)
  {
    (void)memcpy(tx_log[tx_count], data, len);
    tx_log_len[tx_count] = len;
    tx_uart[tx_count] = huart->Instance;
  }
  tx_count++;

  if (tx_count == fail_transmit_number)
  {
    return HAL_ERROR;
  }

  if ((len == 3U) && (data[1] == 0x1FU))
  {
    response[0] = data[0];
    response[1] = 0x1FU;
    response[2] = 0x00U;
    response[3] = 0xC8U;
    response[4] = 0x21U;
    response[5] = 0x03U;
    response[6] = 0x6BU;
    Mock_QueueResponse(response, 7U);
  }
  else if ((len == 3U) && (data[1] == 0x36U))
  {
    int wheel = Mock_WheelIndex(huart, data[0]);
    int64_t signed_position = (wheel >= 0) ? position_reply_units[wheel] : 0;
    uint32_t magnitude = (uint32_t)((signed_position < 0) ?
                                   -signed_position : signed_position);
    response[0] = data[0];
    response[1] = 0x36U;
    response[2] = (signed_position < 0) ? 1U : 0U;
    response[3] = (uint8_t)(magnitude >> 24U);
    response[4] = (uint8_t)(magnitude >> 16U);
    response[5] = (uint8_t)(magnitude >> 8U);
    response[6] = (uint8_t)magnitude;
    response[7] = 0x6BU;
    Mock_QueueResponse(response, 8U);
  }
  else if ((len == 3U) && (data[1] == 0x3AU))
  {
    if (drop_next_status_reply) {
      drop_next_status_reply = false; rx_len = rx_index = 0U;
      response_pending = false; return HAL_OK;
    }
    response[0] = data[0];
    response[1] = 0x3AU;
    response[2] = status_reply_flags;
    response[3] = 0x6BU;
    Mock_QueueResponse(response, 4U);
  }
  else if ((len == 3U) && (data[1] == 0x1AU))
  {
    response[0] = data[0];
    response[1] = 0x1AU;
    response[2] = ZDT_OPTION_CLOSED_LOOP;
    response[3] = 0x6BU;
    Mock_QueueResponse(response, 4U);
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart, uint8_t *data,
                                   uint16_t len, uint32_t timeout_ms)
{
  (void)huart;
  assert(len == 1U);

  if (rx_index < rx_len)
  {
    *data = rx_data[rx_index++];
    if (rx_index == rx_len)
    {
      response_pending = false;
    }
    return HAL_OK;
  }

  response_pending = false;
  mock_tick += timeout_ms;
  return HAL_TIMEOUT;
}

static void Test_SpeedFrame(void)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  const uint8_t expected[] =
  {
    0x03U, 0xF6U, 0x01U, 0x01U, 0xF4U, 0x00U, 0x7BU, 0x00U, 0x6BU
  };

  assert(ZDT_BuildSpeedFrame(frame, 3U, ZDT_DIR_CCW, 500U, 123U,
                             ZDT_SYNC_NOW) == sizeof(expected));
  assert(memcmp(frame, expected, sizeof(expected)) == 0);
}

static void Test_EmmPositionFrame(void)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  const uint8_t expected[] =
  {
    0x01U, 0xFDU, 0x00U, 0x00U, 0x3CU, 0x64U, 0x00U,
    0x00U, 0x03U, 0x20U, 0x02U, 0x00U, 0x6BU
  };

  assert(ZDT_BuildEmmPositionFrame(frame, 1U, ZDT_DIR_CW, 60U, 100U,
                                   800U, ZDT_MOVE_REL_NOW,
                                   ZDT_SYNC_NOW) == sizeof(expected));
  assert(memcmp(frame, expected, sizeof(expected)) == 0);
}

static void Test_EmmSpeedFrame(void)
{
  uint8_t frame[ZDT_FRAME_MAX_LEN];
  const uint8_t expected[] =
  {
    0x01U, 0xF6U, 0x01U, 0x05U, 0xDCU, 0x0AU, 0x00U, 0x6BU
  };

  assert(ZDT_BuildEmmSpeedFrame(frame, 1U, ZDT_DIR_CCW, 1500U, 10U,
                                ZDT_SYNC_NOW) == sizeof(expected));
  assert(memcmp(frame, expected, sizeof(expected)) == 0);
}

static void Test_ReadBeforeInitDoesNotTransmit(void)
{
  zdt_version_t version;

  assert(ZDT_ReadVersion(ZDT_BUS_LEFT, 1U, &version, 20U) == HAL_ERROR);
  assert(tx_count == 0U);
}

static void Test_NegativeRpm(void)
{
  assert(ZDT_Init() == HAL_OK);
  assert(ZDT_SetSpeedRpm(ZDT_BUS_RIGHT, 3U, -12.3f, 500U) == HAL_OK);
  assert(last_tx_len == 9U);
  assert(last_tx[2] == (uint8_t)ZDT_DIR_CCW);
  assert(last_tx[5] == 0x00U);
  assert(last_tx[6] == 0x7BU);
}

static void Test_InvalidWheelDoesNotTransmit(void)
{
  uint32_t before = tx_count;

  assert(ZDT_WheelEnable((zdt_wheel_t)0, true) == HAL_ERROR);
  assert(tx_count == before);
}

static void Test_VersionReadAndImmediateReceive(void)
{
  zdt_version_t version;

  assert(ZDT_Init() == HAL_OK);
  delayed_with_response_pending = false;
  assert(ZDT_ReadVersion(ZDT_BUS_LEFT, 1U, &version, 20U) == HAL_OK);
  assert(!delayed_with_response_pending);
  assert(version.firmware_version == 200U);
  assert(version.hardware_series == 2U);
  assert(version.hardware_type == 1U);
  assert(version.hardware_version == 3U);
}

static void Test_CorruptChecksumRejected(void)
{
  zdt_version_t version;

  assert(ZDT_Init() == HAL_OK);
  corrupt_next_response = true;
  assert(ZDT_ReadVersion(ZDT_BUS_LEFT, 1U, &version, 20U) == HAL_ERROR);
}

static void Test_PositionRead(void)
{
  int64_t position_ddeg = 0;

  assert(ZDT_Init() == HAL_OK);
  assert(ZDT_ReadPosition(ZDT_BUS_RIGHT, 3U, &position_ddeg, 20U) == HAL_OK);
  assert(position_ddeg == 1234);
}

static void Test_StatusRead(void)
{
  uint8_t flags = 0U;

  assert(ZDT_Init() == HAL_OK);
  assert(ZDT_ReadStatusFlags(ZDT_BUS_RIGHT, 3U, &flags, 20U) == HAL_OK);
  assert(flags == ZDT_STATUS_ENABLED);
}

static void Test_OptionsRead(void)
{
  uint8_t flags = 0U;

  assert(ZDT_Init() == HAL_OK);
  assert(ZDT_ReadOptionFlags(ZDT_BUS_LEFT, 1U, &flags, 20U) == HAL_OK);
  assert(flags == ZDT_OPTION_CLOSED_LOOP);
}

static void Test_ChassisForwardDirections(void)
{
  static const uint8_t expected_addr[] = {2U, 1U, 3U, 4U};
  static const uint8_t expected_dir[] =
  {
    ZDT_DIR_CW, ZDT_DIR_CW, ZDT_DIR_CCW, ZDT_DIR_CCW
  };
  uint8_t index;

  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  assert(ZDT_ChassisForwardSpeedEmm(100U, 50U) == HAL_OK);
  assert(tx_count == 6U);
  for (index = 0U; index < 4U; index++)
  {
    assert(tx_log_len[index] == 8U);
    assert(tx_log[index][0] == expected_addr[index]);
    assert(tx_log[index][1] == 0xF6U);
    assert(tx_log[index][2] == expected_dir[index]);
    assert(tx_log[index][5] == 50U);
    assert(tx_log[index][6] == (uint8_t)ZDT_SYNC_CACHE);
  }
}

static void Test_ChassisStopAttemptsAllWheelsAfterFailure(void)
{
  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  fail_transmit_number = 2U;
  assert(ZDT_ChassisStop() == HAL_ERROR);
  assert(tx_count == 6U);
  assert(tx_log[0][1] == 0xFEU);
  assert(tx_log[1][1] == 0xFEU);
  assert(tx_log[2][1] == 0xFEU);
  assert(tx_log[3][1] == 0xFEU);
  assert(tx_log[4][1] == 0xFFU);
  assert(tx_log[5][1] == 0xFFU);
}

static void Test_TurnSpeedMappingAndStopClearsPendingMotion(void)
{
  chassis_motion_status_t status;

  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  assert(ChassisMotion_SubmitTurnRpm(12.0f) == HAL_OK);
  assert(ChassisMotion_Service(100U) == HAL_OK);
  assert(tx_count == 6U);
  assert(tx_log[0][0] == 2U && tx_log[0][2] == ZDT_DIR_CCW);
  assert(tx_log[1][0] == 1U && tx_log[1][2] == ZDT_DIR_CCW);
  assert(tx_log[2][0] == 3U && tx_log[2][2] == ZDT_DIR_CCW);
  assert(tx_log[3][0] == 4U && tx_log[3][2] == ZDT_DIR_CCW);

  assert(ChassisMotion_SubmitTurnRpm(-12.0f) == HAL_OK);
  assert(ChassisMotion_Service(150U) == HAL_OK);
  assert(tx_count == 12U);
  assert(tx_log[6][0] == 2U && tx_log[6][2] == ZDT_DIR_CW);
  assert(tx_log[7][0] == 1U && tx_log[7][2] == ZDT_DIR_CW);
  assert(tx_log[8][0] == 3U && tx_log[8][2] == ZDT_DIR_CW);
  assert(tx_log[9][0] == 4U && tx_log[9][2] == ZDT_DIR_CW);

  ChassisMotion_RequestStop();
  assert(ChassisMotion_Service(200U) == HAL_OK);
  assert(tx_count == 18U);
  assert(tx_log[12][1] == 0xFEU);
  assert(tx_log[13][1] == 0xFEU);
  ChassisMotion_GetStatus(&status);
  assert(!status.motion_pending);
  assert(!status.stop_pending);
  assert(status.last_command_was_stop);
}

static void Test_ForwardArcSpeedMapping(void)
{
  chassis_motion_status_t status;

  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  assert(ChassisMotion_SubmitArcRpm(36.0f, -24.0f) == HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.wheel_rpm[0] == 60.0f);
  assert(status.wheel_rpm[1] == 60.0f);
  assert(status.wheel_rpm[2] == 12.0f);
  assert(status.wheel_rpm[3] == 12.0f);
  assert(ChassisMotion_Service(100U) == HAL_OK);
  assert(tx_count == 6U);
  assert(tx_log[0][2] == ZDT_DIR_CW && tx_log[0][4] == 60U);
  assert(tx_log[1][2] == ZDT_DIR_CW && tx_log[1][4] == 60U);
  assert(tx_log[2][2] == ZDT_DIR_CCW && tx_log[2][4] == 12U);
  assert(tx_log[3][2] == ZDT_DIR_CCW && tx_log[3][4] == 12U);
  assert(ChassisMotion_SubmitArcRpm(20.0f, -20.0f) == HAL_ERROR);
}

static void Test_DriverEnableAndStatusVerification(void)
{
  chassis_motion_status_t status;

  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  assert(ChassisMotion_EnableAndVerify() == HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.drivers_ready);
}

static void TestSpeedFailureCannotBeOverwritten(void)
{
  chassis_motion_status_t status;
  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  assert(ChassisMotion_SubmitTurnRpm(12.0f) == HAL_OK);
  fail_transmit_number = 2U;
  assert(ChassisMotion_Service(100U) == HAL_ERROR);
  ChassisMotion_GetStatus(&status);
  assert(status.stop_pending);
  assert(ChassisMotion_SubmitTurnRpm(15.0f) != HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.stop_pending && !status.motion_pending);
  fail_transmit_number = tx_count + 1U;
  assert(ChassisMotion_Service(150U) == HAL_ERROR);
  fail_transmit_number = tx_count + 1U;
  assert(ChassisMotion_Service(200U) == HAL_ERROR);
  ChassisMotion_GetStatus(&status);
  assert(status.stop_pending);
  fail_transmit_number = 0U;
  assert(ChassisMotion_Service(250U) == HAL_OK);
  assert(ChassisMotion_SubmitTurnRpm(15.0f) != HAL_OK);
}

static void TestIncrementalPositionCompletionAndFaults(void)
{
  HAL_StatusTypeDef result;
  chassis_motion_status_t status;
  unsigned int i;
  uint32_t before_tx;
  /* 845mm / 100RPM plus grade-40 ramp time (1.08s) and 2s settling. */
  assert(ChassisMotion_MoveDurationMs(845.0f,100U) >= 5097U);
  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  assert(ChassisMotion_ForwardDistanceMm(650.0f, 60U, 10U) == HAL_OK);
  ChassisMotion_BeginWait(3000U);
  for (i = 0U; i < 4U; i++)
  {
    mock_tick += 5U;
    before_tx = tx_count;
    assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_BUSY);
    assert(tx_count == before_tx + 1U);
  }
  status_reply_flags = ZDT_STATUS_ENABLED | ZDT_STATUS_IN_POSITION;
  result = HAL_BUSY;
  while (result == HAL_BUSY)
  {
    mock_tick += 5U;
    before_tx = tx_count;
    result = ChassisMotion_PollMoveDone(mock_tick);
    assert(tx_count <= before_tx + 1U);
  }
  assert(result == HAL_OK);

  /* A short move may finish between polls; it must not time out forever. */
  ChassisMotion_BeginWait(500U);
  result = HAL_BUSY;
  while (result == HAL_BUSY)
  {
    mock_tick += 5U;
    result = ChassisMotion_PollMoveDone(mock_tick);
  }
  assert(result == HAL_OK);
  ChassisMotion_BeginWait(1000U);
  status_reply_flags |= ZDT_STATUS_STALL;
  mock_tick += 5U;
  assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_ERROR);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_latched && status.stop_pending);
  assert(ChassisMotion_StrafeDistanceMm(550.0f, 60U, 10U) != HAL_OK);

  ChassisMotion_Init();
  status_reply_flags = ZDT_STATUS_ENABLED;
  ChassisMotion_BeginWait(25U);
  mock_tick += 26U;
  assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_TIMEOUT);
  ChassisMotion_GetStatus(&status);
  assert(status.stop_pending);
}

static void TestRightArcPositionMapping(void)
{
  static const uint8_t expected_speed[] = {60U, 60U, 30U, 30U};
  static const uint32_t expected_pulses[] = {8000U, 8000U, 4000U, 4000U};
  static const uint8_t expected_dir[] =
  {
    ZDT_DIR_CW, ZDT_DIR_CW, ZDT_DIR_CCW, ZDT_DIR_CCW
  };
  unsigned int index;

  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  ChassisMotion_Init();
  /* 90 degrees, 300 mm center radius, 100 mm mecanum rotation radius:
   * the left (outer) wheels travel twice as far and twice as fast. */
  assert(ChassisMotion_ArcRight(90.0f, 300.0f, 100.0f, 60U, 10U) ==
         HAL_OK);
  assert(tx_count == 6U);
  for (index = 0U; index < 4U; index++)
  {
    uint32_t pulses = ((uint32_t)tx_log[index][6] << 24) |
                      ((uint32_t)tx_log[index][7] << 16) |
                      ((uint32_t)tx_log[index][8] << 8) |
                      (uint32_t)tx_log[index][9];
    assert(tx_log[index][0] == ((index == 0U) ? 2U :
                              (index == 1U) ? 1U : (index + 1U)));
    assert(tx_log[index][1] == 0xFDU);
    assert(tx_log[index][2] == expected_dir[index]);
    assert(tx_log[index][3] == 0U);
    assert(tx_log[index][4] == expected_speed[index]);
    assert(pulses == expected_pulses[index]);
  }

  Mock_Reset();
  ChassisMotion_Init();
  assert(ChassisMotion_ArcRight(90.0f, 100.0f, 100.0f, 60U, 10U) ==
         HAL_ERROR);
  assert(tx_count == 0U);
  assert(ChassisMotion_ArcRight(0.0f, 300.0f, 100.0f, 60U, 10U) ==
         HAL_ERROR);
  assert(tx_count == 0U);
}

static void Test_NewChassisMappingAndStrafe(void)
{
  static const zdt_wheel_t wheels[] =
    {ZDT_WHEEL_LF, ZDT_WHEEL_LR, ZDT_WHEEL_RF, ZDT_WHEEL_RR};
  static const uint8_t addresses[] = {2U, 1U, 3U, 4U};
  /* Relative to forward, left strafe reverses LF/RR, right reverses LR/RF. */
  static const uint8_t left_dirs[] =
    {ZDT_DIR_CCW, ZDT_DIR_CW, ZDT_DIR_CCW, ZDT_DIR_CW};
  unsigned int index, direction;
  for (index = 0U; index < 4U; index++)
  {
    zdt_bus_t bus;
    uint8_t addr;
    assert(ZDT_WheelGetBusAddr(wheels[index], &bus, &addr));
    assert(addr == addresses[index]);
    assert(bus == ((index < 2U) ? ZDT_BUS_LEFT : ZDT_BUS_RIGHT));
  }
  for (direction = 0U; direction < 2U; direction++)
  {
    Mock_Reset();
    assert(ZDT_Init() == HAL_OK);
    ChassisMotion_Init();
    assert(ChassisMotion_StrafeDistanceMm(
        (direction == 0U) ? 550.0f : -550.0f, 60U, 10U) == HAL_OK);
    assert(tx_count == 6U);
    for (index = 0U; index < 4U; index++)
    {
      assert(tx_uart[index] == ((index < 2U) ? huart3.Instance : huart2.Instance));
      assert(tx_log[index][0] == addresses[index]);
      assert(tx_log[index][1] == 0xFDU);
      assert(tx_log[index][2] == ((direction == 0U) ? left_dirs[index] :
                                 (uint8_t)(1U - left_dirs[index])));
    }
  }
}

static void TestPositionTimeoutContext(void)
{
  chassis_motion_status_t status;
  unsigned int i;
  Mock_Reset(); assert(ZDT_Init() == HAL_OK); ChassisMotion_Init();
  assert(ChassisMotion_MoveDurationMs(845,100) >= 5097U);
  assert(ChassisMotion_MoveDurationMs(845,100) <= 5098U);
  assert(ChassisMotion_MoveDurationMs(-845,100) == ChassisMotion_MoveDurationMs(845,100));
  assert(ChassisMotion_MoveDurationMs(845,0) == 0);
  ChassisMotion_BeginWait(1000U);
  drop_next_status_reply = true;
  assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_TIMEOUT);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_detail == CHASSIS_DETAIL_STATUS_IO && status.fault_wheel == 0);
  assert(status.stop_pending && status.last_status == HAL_TIMEOUT);
  assert(ChassisMotion_Service(mock_tick) == HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_detail == CHASSIS_DETAIL_STATUS_IO);

  ChassisMotion_Init(); ChassisMotion_BeginWait(1000U);
  for(i=0;i<4;i++) { mock_tick += 5; assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_BUSY); }
  ChassisMotion_GetStatus(&status);
  assert(status.position_seen_mask == 15 && status.position_reached_mask == 0);
  mock_tick += 1000U;
  assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_TIMEOUT);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT);
  assert(status.wait_elapsed_ms >= 1000 && status.wait_limit_ms == 1000);
  assert(ChassisMotion_Service(mock_tick) == HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT && status.position_seen_mask == 15);

  ChassisMotion_Init(); ChassisMotion_BeginWait(1000);
  status_reply_flags = ZDT_STATUS_ENABLED | ZDT_STATUS_STALL;
  assert(ChassisMotion_PollMoveDone(mock_tick) == HAL_ERROR);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_detail == CHASSIS_DETAIL_DRIVER_FLAGS && status.fault_wheel == 0);
  assert(status.fault_flags == (ZDT_STATUS_ENABLED | ZDT_STATUS_STALL));
  puts("position timeout: acceleration-aware budget, RX/deadline/driver distinction survives stop PASS");
}
int main(void)
{
  Mock_Reset();
  Test_SpeedFrame();
  Test_EmmPositionFrame();
  Test_EmmSpeedFrame();
  Test_ReadBeforeInitDoesNotTransmit();
  Test_NegativeRpm();
  Test_InvalidWheelDoesNotTransmit();
  Test_VersionReadAndImmediateReceive();
  Test_CorruptChecksumRejected();
  Test_PositionRead();
  Test_StatusRead();
  Test_OptionsRead();
  Test_ChassisForwardDirections();
  Test_ChassisStopAttemptsAllWheelsAfterFailure();
  Test_TurnSpeedMappingAndStopClearsPendingMotion();
  Test_ForwardArcSpeedMapping();
  Test_DriverEnableAndStatusVerification();
  TestSpeedFailureCannotBeOverwritten();
  TestPositionTimeoutContext();
  TestIncrementalPositionCompletionAndFaults();
  TestRightArcPositionMapping();
  Test_NewChassisMappingAndStrafe();
  puts("zdt_x42s smoke tests: PASS");
  return 0;
}
