#ifndef ARM_MOTOR_TEST_H
#define ARM_MOTOR_TEST_H

#include "arm_motor.h"

/* Current user-authorized bench test. Pure read-only target overrides to 0. */
#ifndef ARM_SINGLE_MOTOR_TEST_MODE
#define ARM_SINGLE_MOTOR_TEST_MODE (1)
#endif

/* Each firmware tests exactly one configured axis at boot; default is base. */
#ifndef ARM_TEST_BOOT_AXIS_ID
#define ARM_TEST_BOOT_AXIS_ID (1)
#endif
#if (ARM_TEST_BOOT_AXIS_ID < 1) || (ARM_TEST_BOOT_AXIS_ID > 3)
#error "ARM_TEST_BOOT_AXIS_ID must be 1, 2 or 3"
#endif

#define ARM_TEST_PULSES (44U) /* 4.95 motor-shaft degrees at 3200 pulses/rev. */
#define ARM_TEST_SPEED_RPM (3U)
#define ARM_TEST_ACCEL_GRADE (200U)
#define ARM_TEST_ENABLE_SETTLE_MS (20U)
#define ARM_TEST_BUS_QUIET_MS (3000U)
#define ARM_TEST_PAUSE_MS (500U)
#define ARM_TEST_POLL_MS (200U)
#define ARM_TEST_TIMEOUT_MS (10000U)
#define ARM_TEST_POSITION_TOL_UNITS (200LL) /* ~1.1 motor-shaft degrees. */

typedef enum
{
  ARM_TEST_IDLE = 0,
  ARM_TEST_CHECKING,
  ARM_TEST_ENABLE_SETTLE,
  ARM_TEST_OUT,
  ARM_TEST_PAUSE,
  ARM_TEST_BACK,
  ARM_TEST_DONE,
  ARM_TEST_FAULT
} ArmMotorTestState;

typedef enum
{
  ARM_TEST_FAULT_NONE = 0,
  ARM_TEST_FAULT_COMM,
  ARM_TEST_FAULT_STALL,
  ARM_TEST_FAULT_NOT_ENABLED,
  ARM_TEST_FAULT_POSITION,
  ARM_TEST_FAULT_TIMEOUT
} ArmMotorTestFault;

typedef struct
{
  ArmMotorTestState state;
  ArmMotorTestFault fault;
  ArmMotorAxis axis;
  HAL_StatusTypeDef hal_status;
  HAL_StatusTypeDef stop_status;
  int64_t start_position;
  int64_t latest_position;
  uint8_t motor_flags;
} ArmMotorTestStatus;

/* ZDT transport must already be initialized. Main-loop only, no ISR calls.
 * Starts one selected motor, never clears coordinates or homes. Motors remain
 * enabled/holding after a test or fault; stop is attempted on motion faults. */
void ArmMotorTest_Init(void);
bool ArmMotorTest_Start(ArmMotorAxis axis);
void ArmMotorTest_Update(uint32_t now_ms);
bool ArmMotorTest_IsActive(void);
const ArmMotorTestStatus *ArmMotorTest_GetStatus(void);

#endif
