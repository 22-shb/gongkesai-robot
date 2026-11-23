#include "arm_motor_release.h"
#include "usart.h"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>

UART_HandleTypeDef huart2 = {.Instance = (void *)2};
UART_HandleTypeDef huart3 = {.Instance = (void *)3};
UART_HandleTypeDef huart4 = {.Instance = (void *)4};
static uint32_t tick, transmissions, stops, disables;
static uint8_t enabled_mask, checked_mask, stopped_mask, disable_attempt_mask;
static uint8_t fail_stop_id, fail_disable_id, refuse_id, silent_before, silent_after;
static uint8_t rx[4], rx_index, rx_len;

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout)
{
  uint8_t id = data[0], code = data[1], bit;
  (void)timeout;
  assert(uart == &huart4 && id >= 1U && id <= 3U);
  assert(data[len - 1U] == 0x6BU);
  bit = (uint8_t)(1U << (id - 1U));
  transmissions++;
  rx_index = rx_len = 0U;
  if (code == 0x3AU)
  {
    assert(len == 3U);
    checked_mask |= bit;
    if ((id == silent_before && disable_attempt_mask == 0U) ||
        (id == silent_after && (disable_attempt_mask & bit) != 0U))
    {
      return HAL_OK;
    }
    rx[0] = id; rx[1] = code;
    rx[2] = (enabled_mask & bit) ? ZDT_STATUS_ENABLED : 0U;
    rx[3] = 0x6BU; rx_len = 4U;
  }
  else if (code == 0xFEU)
  {
    assert(checked_mask == 7U && len == 5U);
    assert(data[2] == 0x98U && data[3] == 0U);
    stops++;
    if (id == fail_stop_id) { return HAL_ERROR; }
    stopped_mask |= bit;
  }
  else
  {
    /* Any enable, movement, broadcast, clear or persistence command fails. */
    assert(code == 0xF3U && len == 6U && stopped_mask == 7U);
    assert(data[2] == 0xABU && data[3] == 0U && data[4] == 0U);
    disables++; disable_attempt_mask |= bit;
    if (id == fail_disable_id) { return HAL_ERROR; }
    if (id != refuse_id) { enabled_mask &= (uint8_t)~bit; }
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

static void Reset(void)
{
  tick = transmissions = stops = disables = 0U;
  enabled_mask = 7U;
  checked_mask = stopped_mask = disable_attempt_mask = 0U;
  fail_stop_id = fail_disable_id = refuse_id = silent_before = silent_after = 0U;
  rx_len = rx_index = 0U;
  assert(ZDT_Init() == HAL_OK);
}

int main(void)
{
  ArmMotorReleaseStatus status;
  uint8_t id;
  Reset();
  assert(ArmMotorRelease_All(NULL) == HAL_ERROR && transmissions == 0U);
  assert(ArmMotorRelease_All(&status) == HAL_OK);
  assert(status.stop_sent_mask == 7U && status.disable_sent_mask == 7U);
  assert(status.released_mask == 7U && enabled_mask == 0U);
  assert(stops == 3U && disables == 3U);
  for (id = 0U; id < 3U; id++) { assert(status.axis_status[id] == HAL_OK); }

  for (id = 1U; id <= 3U; id++)
  {
    Reset(); silent_before = id;
    assert(ArmMotorRelease_All(&status) == HAL_TIMEOUT);
    assert(stops == 0U && disables == 0U && enabled_mask == 7U);
    assert(status.released_mask == 0U);
    Reset(); fail_stop_id = id;
    assert(ArmMotorRelease_All(&status) == HAL_ERROR);
    assert(stops == 3U && disables == 0U && enabled_mask == 7U);
    Reset(); fail_disable_id = id;
    assert(ArmMotorRelease_All(&status) == HAL_ERROR);
    assert(disables == 3U && status.axis_status[id - 1U] == HAL_ERROR);
    assert(status.released_mask == (uint8_t)(7U & ~(1U << (id - 1U))));
    Reset(); refuse_id = id;
    assert(ArmMotorRelease_All(&status) == HAL_ERROR);
    assert(status.axis_status[id - 1U] == HAL_ERROR);
    assert((status.released_mask & (1U << (id - 1U))) == 0U);
    Reset(); silent_after = id;
    assert(ArmMotorRelease_All(&status) == HAL_TIMEOUT);
    assert(status.axis_status[id - 1U] == HAL_TIMEOUT);
    assert((status.released_mask & (1U << (id - 1U))) == 0U);
  }
  Reset(); enabled_mask = 0U;
  assert(ArmMotorRelease_All(&status) == HAL_OK && status.released_mask == 7U);
  puts("arm_motor_release: stop/disable all UART4 IDs, verified flags, faults PASS");
  return 0;
}
