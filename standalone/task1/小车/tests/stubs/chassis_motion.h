#ifndef TEST_CHASSIS_H
#define TEST_CHASSIS_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>
typedef struct { bool stop_pending, stop_confirmed, fault_latched, motion_pending; } chassis_motion_status_t;
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void);
void ChassisMotion_GetStatus(chassis_motion_status_t *status);
void ChassisMotion_RequestStop(void);
HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf, float lr, float rf, float rr);
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now);
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now);
#endif
