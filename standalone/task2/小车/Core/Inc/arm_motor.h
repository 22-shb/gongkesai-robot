#ifndef ARM_MOTOR_H
#define ARM_MOTOR_H

#include "zdt_x42s.h"

/* User-confirmed physical ID map; array order follows IDs, not joint order. */
typedef enum
{
  ARM_AXIS_BASE = 1,
  ARM_AXIS_ELBOW = 2,
  ARM_AXIS_SHOULDER = 3
} ArmMotorAxis;

#define ARM_MOTOR_COUNT (3U)
#define ARM_READ_TIMEOUT_MS (20U)
#define ARM_READ_PERIOD_MS (100U) /* Round-robin: each axis every >=300 ms. */

#ifndef ARM_READ_ONLY_MODE
#define ARM_READ_ONLY_MODE (1) /* Current commissioning: arm only, chassis off. */
#endif

typedef struct
{
  int64_t position_units;   /* Emm cumulative feedback: 65536 units/rev. */
  uint16_t encoder_units;   /* Calibrated ABSOLUTE single turn: 0..65535. */
  uint8_t motor_flags;
  uint32_t sample_tick_ms;
} ArmMotorReading;

typedef struct
{
  ArmMotorReading axis[ARM_MOTOR_COUNT]; /* Base, elbow, shoulder. */
} ArmMotorPose;

/* Main-loop APIs. UART4 must be initialized; no ISR or concurrent callers.
 * These functions ONLY QUERY. They do not change enable, zero, configuration,
 * or target position. They cannot prevent driver-configured automatic motion.
 * Captured positions are not a persistent multi-turn homing reference. */
HAL_StatusTypeDef ArmMotor_Init(void);
HAL_StatusTypeDef ArmMotor_ReadVersion(ArmMotorAxis axis, zdt_version_t *version);
HAL_StatusTypeDef ArmMotor_ReadAxis(ArmMotorAxis axis, ArmMotorReading *reading);
/* Transactional publication: on any failure, *pose remains unchanged.
 * Axes are queried sequentially; hold the arm still when teaching a pose. */
HAL_StatusTypeDef ArmMotor_ReadPose(ArmMotorPose *pose);
float ArmMotor_PositionDegrees(int64_t units);
float ArmMotor_EncoderDegrees(uint16_t units);

#endif
