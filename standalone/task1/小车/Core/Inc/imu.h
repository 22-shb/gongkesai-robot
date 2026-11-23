#ifndef IMU_H
#define IMU_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool imu_init(void);
void imu_update(void);
bool imu_is_valid(void);
bool imu_is_valid_at(uint32_t now_ms);
float imu_get_yaw_deg(void);
float imu_get_gyro_z_dps(void);
bool imu_has_gyro_z(void);
uint32_t imu_get_last_update_ms(void);
void imu_zero_yaw(void);
float angle_wrap_180(float deg);
float shortest_angle_error(float target_deg, float current_deg);

/* Testable adapter entry; production data enters through imu_update(). */
void imu_on_rvc_sample(int16_t yaw_cdeg, uint32_t sample_tick);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
