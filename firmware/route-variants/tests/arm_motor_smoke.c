#include "arm_motor.h"
#include "usart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2 = {.Instance = (void *)2};
UART_HandleTypeDef huart3 = {.Instance = (void *)3};
UART_HandleTypeDef huart4 = {.Instance = (void *)4};
static uint32_t tick, tx_count;
static uint8_t rx[32], rx_size, rx_index;
static uint8_t fail_addr, bad_sign, corrupt_code, silent_code;
static bool inject_noise, fail_tx;
static int64_t positions[3] = {65536, -131072, UINT32_MAX};
static uint16_t encoders[3] = {0, 32768, 65535};

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout)
{
  uint8_t axis, code, n = 0U;
  uint32_t mag;
  (void)timeout;
  assert(uart == &huart4); /* Even same IDs must never go to chassis buses. */
  assert(len == 3U && data[2] == 0x6BU);
  assert(data[0] >= 1U && data[0] <= 3U);
  axis = (uint8_t)(data[0] - 1U);
  code = data[1];
  assert(code == 0x1FU || code == 0x31U || code == 0x36U || code == 0x3AU);
  tx_count++;
  rx_index = rx_size = 0U;
  if (fail_tx) { return HAL_ERROR; }
  if ((data[0] == fail_addr) || (code == silent_code)) { return HAL_OK; }
  if (inject_noise)
  {
    rx[n++] = 99U; rx[n++] = code; rx[n++] = 0x6BU;
    rx[n++] = data[0]; rx[n++] = 0x44U;
  }
  rx[n++] = data[0]; rx[n++] = code;
  if (code == 0x36U)
  {
    rx[n++] = bad_sign ? 2U : ((positions[axis] < 0) ? 1U : 0U);
    mag = (uint32_t)((positions[axis] < 0) ? -positions[axis] : positions[axis]);
    rx[n++] = (uint8_t)(mag >> 24); rx[n++] = (uint8_t)(mag >> 16);
    rx[n++] = (uint8_t)(mag >> 8); rx[n++] = (uint8_t)mag;
  }
  else if (code == 0x31U)
  {
    rx[n++] = (uint8_t)(encoders[axis] >> 8);
    rx[n++] = (uint8_t)encoders[axis];
  }
  else if (code == 0x1FU)
  {
    rx[n++] = 1U; rx[n++] = 244U; /* 500 = firmware V5.0.0 */
    rx[n++] = 3U; rx[n++] = 10U; /* X series, 42 motor, hardware V1.0 */
  }
  else { rx[n++] = 0x83U; }
  rx[n++] = (code == corrupt_code) ? 0U : 0x6BU;
  rx_size = n;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *uart, uint8_t *data,
                                  uint16_t len, uint32_t timeout)
{
  assert(len == 1U);
  if (uart == &huart4 && rx_index < rx_size)
  {
    *data = rx[rx_index++];
    return HAL_OK;
  }
  tick += timeout;
  return HAL_TIMEOUT;
}

int main(void)
{
  ArmMotorPose pose, before;
  ArmMotorReading reading;
  zdt_version_t version;
  uint32_t sent;
  uint16_t encoder = 123U;

  memset(&pose, 0, sizeof(pose));
  assert(ArmMotor_ReadPose(&pose) == HAL_ERROR && tx_count == 0U);
  huart4.Instance = NULL;
  assert(ArmMotor_Init() == HAL_ERROR);
  huart4.Instance = (void *)4;
  assert(ArmMotor_Init() == HAL_OK && tx_count == 0U);
  assert(ArmMotor_ReadVersion(ARM_AXIS_BASE, &version) == HAL_OK);
  assert(version.firmware_version == 500U && version.hardware_type == 3U);
  assert(ArmMotor_ReadPose(&pose) == HAL_OK);
  assert(pose.axis[0].position_units == 65536);
  assert(pose.axis[1].position_units == -131072);
  assert(pose.axis[2].position_units == UINT32_MAX);
  assert(pose.axis[1].encoder_units == 32768U);
  assert(pose.axis[2].encoder_units == 65535U);
  assert(pose.axis[0].motor_flags == 0x83U);
  assert(fabsf(ArmMotor_PositionDegrees(-131072) + 720.0f) < 0.001f);
  assert(fabsf(ArmMotor_EncoderDegrees(32768U) - 180.0f) < 0.001f);

  sent = tx_count;
  assert(ArmMotor_ReadAxis((ArmMotorAxis)0, &reading) == HAL_ERROR);
  assert(ArmMotor_ReadAxis((ArmMotorAxis)4, &reading) == HAL_ERROR);
  assert(ArmMotor_ReadAxis(ARM_AXIS_BASE, NULL) == HAL_ERROR);
  assert(ArmMotor_ReadPose(NULL) == HAL_ERROR);
  assert(ArmMotor_ReadVersion(ARM_AXIS_BASE, NULL) == HAL_ERROR);
  assert(ZDT_ReadEncoder(ZDT_BUS_ARM, 0U, &encoder, 20U) == HAL_ERROR);
  assert(ZDT_ReadEncoder(ZDT_BUS_ARM, 1U, &encoder, 0U) == HAL_ERROR);
  assert(tx_count == sent);

  before = pose;
  fail_addr = 2U;
  assert(ArmMotor_ReadPose(&pose) == HAL_TIMEOUT);
  assert(memcmp(&pose, &before, sizeof(pose)) == 0);
  fail_addr = 0U;
  corrupt_code = 0x31U;
  assert(ZDT_ReadEncoder(ZDT_BUS_ARM, 1U, &encoder, 20U) == HAL_ERROR);
  assert(encoder == 123U);
  assert(ArmMotor_ReadPose(&pose) == HAL_ERROR);
  assert(memcmp(&pose, &before, sizeof(pose)) == 0);
  corrupt_code = 0U;
  silent_code = 0x3AU;
  assert(ArmMotor_ReadPose(&pose) == HAL_TIMEOUT);
  assert(memcmp(&pose, &before, sizeof(pose)) == 0);
  silent_code = 0U;
  bad_sign = 1U;
  assert(ArmMotor_ReadPose(&pose) == HAL_ERROR);
  assert(memcmp(&pose, &before, sizeof(pose)) == 0);
  bad_sign = 0U;
  fail_tx = true;
  assert(ArmMotor_ReadAxis(ARM_AXIS_BASE, &reading) == HAL_ERROR);
  fail_tx = false;
  inject_noise = true;
  assert(ArmMotor_ReadPose(&pose) == HAL_OK);
  inject_noise = false;
  tick = UINT32_MAX - 2U;
  assert(ArmMotor_Init() == HAL_OK);
  assert(ArmMotor_ReadPose(&pose) == HAL_OK); /* Tick wrap, frame-gap recovery. */
  huart4.Instance = NULL;
  assert(ArmMotor_ReadPose(&pose) == HAL_ERROR);
  puts("arm_motor: UART4 reads, malformed frames, timeouts, capture atomicity PASS");
  return 0;
}
