#ifndef ARM_CIRCLE_DEMO_H
#define ARM_CIRCLE_DEMO_H
#include "arm_action1.h"
#include "arm_circle_path.h"

typedef enum {
  ARM_CIRCLE_TEACH_HOME, ARM_CIRCLE_TEACH_FRONT, ARM_CIRCLE_WAIT_START,
  ARM_CIRCLE_COUNTDOWN, ARM_CIRCLE_RUNNING,
  ARM_CIRCLE_DONE, ARM_CIRCLE_STOPPED, ARM_CIRCLE_FAULT
} ArmCircleState;
typedef struct {
  ArmCircleState state;
  HAL_StatusTypeDef last_status;
  uint8_t error; /* 1=capture, 3=path, 4=motion. */
  unsigned waypoint;
  uint32_t countdown_seconds;
  int32_t front_cdeg[3];
} ArmCircleStatus;
/* Main-loop only, after boot has inhibited chassis and verified arm release. */
void ArmCircleDemo_Init(void);
void ArmCircleDemo_Press(void);
void ArmCircleDemo_Update(uint32_t now_ms);
const ArmCircleStatus *ArmCircleDemo_GetStatus(void);
/* Implemented only in this demo's isolated executor, not production. */
bool ArmCircleMotion_Move(const int32_t offsets[3]);
bool ArmCircleMotion_StreamBegin(const int32_t front[3]);
void ArmCircleMotion_StreamUpdate(uint32_t now_ms);
bool ArmCircleMotion_StreamActive(void);
float ArmCircleMotion_StreamProgress(void);
void ArmCircleMotion_StreamCancel(void);
#endif
