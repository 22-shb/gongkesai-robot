#ifndef ARM_CHASSIS_SEQUENCE_H
#define ARM_CHASSIS_SEQUENCE_H
#include "map_path.h"
#include "arm_action1.h"
#ifndef ARM_CHASSIS_SEQUENCE_MODE
#define ARM_CHASSIS_SEQUENCE_MODE (0)
#endif
#ifndef ARM_CHASSIS_TEACH_MODE
#define ARM_CHASSIS_TEACH_MODE (0)
#endif
#if (ARM_CHASSIS_TEACH_MODE != 0) && (ARM_CHASSIS_TEACH_MODE != 1)
#error "ARM_CHASSIS_TEACH_MODE must be 0 or 1"
#endif
typedef enum {
  ARM_CHASSIS_WAIT_START = 0,
  ARM_CHASSIS_STARTING, ARM_CHASSIS_RUNNING, ARM_CHASSIS_FOLLOWING,
  ARM_CHASSIS_DONE,
  ARM_CHASSIS_STOPPED, ARM_CHASSIS_FAULT
} ArmChassisState;
typedef enum {
  ARM_CHASSIS_ERROR_NONE = 0, ARM_CHASSIS_ERROR_CHASSIS,
  ARM_CHASSIS_ERROR_ROUTE, ARM_CHASSIS_ERROR_ARM, ARM_CHASSIS_ERROR_TASK1,
  ARM_CHASSIS_ERROR_QR, ARM_CHASSIS_ERROR_TASK2, ARM_CHASSIS_ERROR_TASK3
} ArmChassisError;
typedef struct {
  ArmChassisState state;
  ArmChassisError error;
  HAL_StatusTypeDef chassis_stop_status;
} ArmChassisStatus;
/* Main-loop only. In teach mode PA0 confirms the manually aligned arm zero,
 * starts the map, and dispatches arm action 1 with the first forward move.
 * After route step 2 completes, retract and route step 3 start together. */
void ArmChassisSequence_Init(void);
bool ArmChassisSequence_Start(const MapStep *steps, uint16_t count);
void ArmChassisSequence_Update(uint32_t now_ms);
void ArmChassisSequence_Stop(void);
const ArmChassisStatus *ArmChassisSequence_GetStatus(void);
#endif
