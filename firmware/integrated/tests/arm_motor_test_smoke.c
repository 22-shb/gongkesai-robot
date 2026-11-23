#include "arm_motor_test.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>

UART_HandleTypeDef huart2 = {.Instance = (void *)2};
UART_HandleTypeDef huart3 = {.Instance = (void *)3};
UART_HandleTypeDef huart4 = {.Instance = (void *)4};
static uint32_t tick, transmissions, moves, enables, stops;
static uint8_t selected_id, silent_code, rx[8], rx_len, rx_index;
static bool enabled, stall, ignore_moves, deny_enable, fail_move;
static int64_t position;
static uint8_t directions[2];

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout)
{
  uint8_t code = data[1];
  uint32_t magnitude;
  (void)timeout;
  assert(uart == &huart4 && data[0] == selected_id);
  assert(data[len - 1U] == 0x6BU);
  transmissions++;
  rx_index = rx_len = 0U;
  if (code == 0xF3U)
  {
    assert(len == 6U && data[2] == 0xABU && data[3] == 1U && data[4] == 0U);
    enables++;
    if (!deny_enable) { enabled = true; }
  }
  else if (code == 0xFDU)
  {
    assert(enabled && len == 13U && moves < 2U);
    assert(data[3] == 0U && data[4] == ARM_TEST_SPEED_RPM);
    assert(data[5] == ARM_TEST_ACCEL_GRADE);
    assert(data[6] == 0U && data[7] == 0U && data[8] == 0U);
    assert(data[9] == ARM_TEST_PULSES && data[10] == 2U && data[11] == 0U);
    directions[moves++] = data[2];
    if (fail_move) { return HAL_ERROR; }
    if (!ignore_moves)
    {
      int64_t delta = (int64_t)ARM_TEST_PULSES * 65536 / ZDT_EMM_PULSES_PER_REV;
      position += (data[2] == 0U) ? delta : -delta;
    }
  }
  else if (code == 0xFEU)
  {
    assert(len == 5U && data[2] == 0x98U && data[3] == 0U);
    stops++;
  }
  else { assert(code == 0x36U || code == 0x3AU); }
  if (code == silent_code) { return HAL_OK; }
  rx[0] = selected_id; rx[1] = code;
  if (code == 0x36U)
  {
    magnitude = (uint32_t)((position < 0) ? -position : position);
    rx[2] = (position < 0) ? 1U : 0U;
    rx[3] = (uint8_t)(magnitude >> 24); rx[4] = (uint8_t)(magnitude >> 16);
    rx[5] = (uint8_t)(magnitude >> 8); rx[6] = (uint8_t)magnitude;
    rx[7] = 0x6BU; rx_len = 8U;
  }
  else
  {
    rx[2] = (code == 0x3AU) ?
        (uint8_t)((enabled ? ZDT_STATUS_ENABLED : 0U) |
                  (ignore_moves ? 0U : ZDT_STATUS_IN_POSITION) |
                  (stall ? ZDT_STATUS_STALL : 0U)) : ZDT_REPLY_OK;
    rx[3] = 0x6BU; rx_len = 4U;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *uart, uint8_t *data,
                                  uint16_t len, uint32_t timeout)
{
  assert(len == 1U);
  if (uart == &huart4 && rx_index < rx_len)
  {
    *data = rx[rx_index++]; return HAL_OK;
  }
  tick += timeout; return HAL_TIMEOUT;
}

static void Reset(uint8_t id)
{
  tick = transmissions = moves = enables = stops = 0U;
  selected_id = id; silent_code = rx_len = rx_index = 0U;
  enabled = stall = ignore_moves = deny_enable = fail_move = false;
  position = -123456;
  assert(ZDT_Init() == HAL_OK);
  ArmMotorTest_Init();
}

static void Step(uint32_t ms)
{
  tick += ms;
  ArmMotorTest_Update(tick);
}

static void StartOut(void)
{
  assert(ArmMotorTest_Start((ArmMotorAxis)selected_id));
  assert(moves == 0U && enables == 0U); /* Start does not emit commands. */
  Step(0U);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_ENABLE_SETTLE);
  assert(moves == 0U && enables == 1U);
  Step(ARM_TEST_ENABLE_SETTLE_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_OUT && moves == 1U);
}

int main(void)
{
  uint32_t sent;
  Reset(1U);
  assert(!ArmMotorTest_Start((ArmMotorAxis)0));
  assert(!ArmMotorTest_Start((ArmMotorAxis)4));
  StartOut();
  assert(!ArmMotorTest_Start(ARM_AXIS_ELBOW));
  sent = transmissions;
  Step(1000U);
  assert(transmissions == sent); /* No polling during initial motion. */
  Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_PAUSE);
  Step(ARM_TEST_PAUSE_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_BACK && moves == 2U);
  Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_DONE);
  assert(position == -123456 && enabled && stops == 1U);
  assert(directions[0] == ZDT_DIR_CW && directions[1] == ZDT_DIR_CCW);
  sent = transmissions;
  Step(30000U);
  assert(transmissions == sent); /* No repeats on done. */

  Reset(1U); silent_code = 0x36U;
  assert(ArmMotorTest_Start(ARM_AXIS_BASE)); Step(0U);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_COMM);
  assert(enables == 0U && moves == 0U && stops == 0U);
  Reset(1U); stall = true;
  assert(ArmMotorTest_Start(ARM_AXIS_BASE)); Step(0U);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_STALL);
  assert(enables == 0U && moves == 0U);

  Reset(1U); deny_enable = true;
  assert(ArmMotorTest_Start(ARM_AXIS_BASE)); Step(0U);
  Step(ARM_TEST_ENABLE_SETTLE_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_NOT_ENABLED);
  assert(moves == 0U && stops == 1U);
  Reset(1U); fail_move = true;
  assert(ArmMotorTest_Start(ARM_AXIS_BASE)); Step(0U);
  Step(ARM_TEST_ENABLE_SETTLE_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_COMM && stops == 1U);

  Reset(1U); StartOut(); silent_code = 0x36U;
  Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_COMM);
  assert(moves == 1U && stops == 1U); /* Never blindly return after lost feedback. */
  Reset(1U); StartOut(); stall = true; Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_STALL && stops == 1U);
  Reset(1U); StartOut(); position += 3000; Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_POSITION && moves == 1U);
  Reset(1U); ignore_moves = true; StartOut(); Step(ARM_TEST_TIMEOUT_MS);
  assert(ArmMotorTest_GetStatus()->fault == ARM_TEST_FAULT_TIMEOUT && stops == 1U);

  Reset(2U); tick = UINT32_MAX - 10U; StartOut();
  Step(ARM_TEST_BUS_QUIET_MS); Step(ARM_TEST_PAUSE_MS); Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_DONE && position == -123456);
  /* Shoulder commissioning must keep every UART4 frame addressed to 3. */
  Reset(3U); StartOut();
  assert(ArmMotorTest_GetStatus()->axis == ARM_AXIS_SHOULDER);
  Step(ARM_TEST_BUS_QUIET_MS); Step(ARM_TEST_PAUSE_MS); Step(ARM_TEST_BUS_QUIET_MS);
  assert(ArmMotorTest_GetStatus()->state == ARM_TEST_DONE && position == -123456);
  assert(moves == 2U && stops == 1U && enabled);
  puts("arm_motor_test: selected UART4 axis, CW/CCW frames, gating, quiet bus, faults PASS");
  return 0;
}
