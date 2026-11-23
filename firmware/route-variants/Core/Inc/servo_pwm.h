#ifndef SERVO_PWM_H
#define SERVO_PWM_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* Reference: Zhongling 270-degree PWM servo handbook. No position feedback. */
#define SERVO_PWM_MIN_US (500U)
#define SERVO_PWM_MAX_US (2500U)
#define SERVO_PWM_MAX_DEG (270U)
#define SERVO_PWM_CENTER_DEG (135U)

/* Optional commissioning mode; disabled after the successful bench test. */
#ifndef SERVO_PWM_TEST_ON_BOOT
#define SERVO_PWM_TEST_ON_BOOT (0)
#endif

/* Main-loop only. Initialize TIM1 and TIM2 first; both outputs start at 135 deg. */
HAL_StatusTypeDef ServoPWM_Init(void);
/* Start TIM1 CH1 (PE9) and TIM2 CH3 (PA2) at the requested first-frame angles.
 * Startup only, after MX_TIM1_Init() and MX_TIM2_Init(). */
HAL_StatusTypeDef ServoPWM_InitAtAngles(uint16_t ch1_angle_deg,
                                       uint16_t ch2_angle_deg);
/* Start only TIM1 CH1 (PE9) at the requested angle from its first PWM frame. */
HAL_StatusTypeDef ServoPWM_InitCh1AtAngle(uint16_t angle_deg);
/* Returns zero for an invalid angle. Rounds to the nearest microsecond. */
uint16_t ServoPWM_AngleToPulseUs(uint16_t angle_deg);
/* Logical servo selectors: TIM_CHANNEL_1 is PE9 and TIM_CHANNEL_2 is PA2. */
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel, uint16_t angle_deg);
/* Verify PWM compare register, not measured mechanical servo position. */
bool ServoPWM_CommandMatchesAngle(uint32_t channel, uint16_t angle_deg);

/* Blocking, one pass: PE9 first, then PA2; both finish holding 135 degrees.
 * Observer reports commanded checkpoints, not measured shaft positions. */
typedef void (*ServoPWM_TestObserver)(uint32_t channel, uint16_t target_deg);
HAL_StatusTypeDef ServoPWM_Test270(ServoPWM_TestObserver observer);

#endif
