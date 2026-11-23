#include "imu.h"

#include "bno085_uart.h"
#include "robot_config.h"

#include <math.h>
#include <string.h>

typedef struct
{
  float raw_yaw_deg;
  float zero_yaw_deg;
  float yaw_rate_dps;
  uint32_t last_update_ms;
  bool initialized;
  bool has_sample;
  bool has_rate;
} imu_context_t;

static imu_context_t imu;

float angle_wrap_180(float deg)
{
  if (!isfinite(deg))
  {
    return 0.0f;
  }
  while (deg >= 180.0f)
  {
    deg -= 360.0f;
  }
  while (deg < -180.0f)
  {
    deg += 360.0f;
  }
  return deg;
}

float shortest_angle_error(float target_deg, float current_deg)
{
  return angle_wrap_180(target_deg - current_deg);
}

bool imu_init(void)
{
  HAL_StatusTypeDef status;

  (void)memset(&imu, 0, sizeof(imu));
  status = BNO085_UART_Init();
  imu.initialized = (status == HAL_OK);
  return imu.initialized;
}

void imu_on_rvc_sample(int16_t yaw_cdeg, uint32_t sample_tick)
{
  float yaw_deg = angle_wrap_180(ROBOT_IMU_YAW_SIGN *
                                 ((float)yaw_cdeg / 100.0f));

  if (imu.has_sample)
  {
    uint32_t dt_ms = sample_tick - imu.last_update_ms;

    if ((dt_ms > 0U) && (dt_ms <= ROBOT_IMU_TIMEOUT_MS))
    {
      float rate = shortest_angle_error(yaw_deg, imu.raw_yaw_deg) *
                   (1000.0f / (float)dt_ms);
      if (fabsf(rate) <= 1000.0f)
      {
        imu.yaw_rate_dps = imu.has_rate ?
            ((0.7f * imu.yaw_rate_dps) + (0.3f * rate)) : rate;
        imu.has_rate = true;
      }
      else
      {
        imu.has_rate = false;
        imu.yaw_rate_dps = 0.0f;
      }
    }
    else
    {
      imu.has_rate = false;
      imu.yaw_rate_dps = 0.0f;
    }
  }
  else
  {
    imu.zero_yaw_deg = yaw_deg;
  }

  imu.raw_yaw_deg = yaw_deg;
  imu.last_update_ms = sample_tick;
  imu.has_sample = true;
}

void imu_update(void)
{
  bno085_rvc_data_t data;
  uint32_t sample_tick;

  if (!imu.initialized)
  {
    return;
  }
  (void)BNO085_UART_Update();
  if (BNO085_UART_GetLatestWithTick(&data, &sample_tick))
  {
    imu_on_rvc_sample(data.yaw_cdeg, sample_tick);
  }
}

bool imu_is_valid_at(uint32_t now_ms)
{
  return imu.initialized && imu.has_sample &&
         ((now_ms - imu.last_update_ms) <= ROBOT_IMU_TIMEOUT_MS);
}

bool imu_is_valid(void)
{
  return imu_is_valid_at(HAL_GetTick());
}

float imu_get_yaw_deg(void)
{
  return angle_wrap_180(imu.raw_yaw_deg - imu.zero_yaw_deg);
}

float imu_get_gyro_z_dps(void)
{
  return imu.has_rate ? imu.yaw_rate_dps : 0.0f;
}

bool imu_has_gyro_z(void)
{
  /* RVC has no gyro-z field; this flag means the differentiated estimate is
   * fresh enough to use as damping, not that raw gyro data is available. */
  return imu.has_rate;
}

uint32_t imu_get_last_update_ms(void)
{
  return imu.last_update_ms;
}

void imu_zero_yaw(void)
{
  if (imu.has_sample)
  {
    imu.zero_yaw_deg = imu.raw_yaw_deg;
  }
}
