/**
  ******************************************************************************
  * @file    zdt_motor_test.h
  * @brief   Read-only discovery and optional motion test for four ZDT motors
  ******************************************************************************
  */

#ifndef ZDT_MOTOR_TEST_H
#define ZDT_MOTOR_TEST_H

#include "zdt_x42s.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZDT_MOTOR_COUNT (4U)

typedef enum
{
  ZDT_MOTOR_PROBE_NOT_RUN = 0,
  ZDT_MOTOR_PROBE_OK,
  ZDT_MOTOR_PROBE_TIMEOUT,
  ZDT_MOTOR_PROBE_ERROR
} zdt_motor_probe_status_t;

typedef struct
{
  zdt_wheel_t wheel;
  zdt_bus_t bus;
  uint8_t addr;
  zdt_motor_probe_status_t status;
  zdt_version_t version;
} zdt_motor_probe_t;

typedef enum
{
  ZDT_MOTION_NOT_RUN = 0,
  ZDT_MOTION_READ_START,
  ZDT_MOTION_READ_OPTIONS,
  ZDT_MOTION_ENABLE,
  ZDT_MOTION_MOVE_OUT,
  ZDT_MOTION_WAIT_OUT,
  ZDT_MOTION_MOVE_BACK,
  ZDT_MOTION_WAIT_BACK,
  ZDT_MOTION_DONE
} zdt_motion_stage_t;

typedef struct
{
  zdt_wheel_t wheel;
  zdt_motion_stage_t stage;
  HAL_StatusTypeDef status;
  int64_t start_ddeg;
  int64_t latest_ddeg;
  uint32_t requested_ddeg;
  uint8_t motor_flags;
  uint8_t option_flags;
  bool control_reply_valid;
  uint8_t control_reply;
} zdt_motion_result_t;

/* Uses only the read-version command. It does not enable or move a motor. */
uint8_t ZDT_MotorTest_ProbeAll(void);
const zdt_motor_probe_t *ZDT_MotorTest_GetResults(void);
void ZDT_MotorTest_ShowOnOLED(void);

/* Run only with the chassis raised. Each discovered wheel moves out and back. */
HAL_StatusTypeDef ZDT_MotorTest_Wiggle(float deg, float rpm);
HAL_StatusTypeDef ZDT_MotorTest_DriveDemo(uint16_t speed_rpm,
                                          uint8_t accel_grade,
                                          uint32_t speed_time_ms);
const zdt_motion_result_t *ZDT_MotorTest_GetMotionResult(void);
void ZDT_MotorTest_ShowMotionResultOnOLED(void);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_MOTOR_TEST_H */
