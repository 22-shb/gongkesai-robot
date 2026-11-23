#ifndef TASK1_SEQUENCE_H
#define TASK1_SEQUENCE_H
#include <stdbool.h>
#include <stdint.h>
#include "vision_align.h"

typedef enum { TASK1_SEQUENCE_IDLE, TASK1_SEQUENCE_ROUTE, TASK1_SEQUENCE_WAIT_ARM,
  TASK1_SEQUENCE_ALIGNING, TASK1_SEQUENCE_DONE, TASK1_SEQUENCE_STOPPED,
  TASK1_SEQUENCE_FAULT, TASK1_SEQUENCE_PICK_PLACE, TASK1_SEQUENCE_SINGLE,
  TASK1_SEQUENCE_RETRACT, TASK1_SEQUENCE_PREP_VIEW } Task1SequenceState;

void Task1Sequence_Init(void);
/* Dispatch arm and servo targets only. The map still owns the chassis. */
bool Task1Sequence_PrepareObservation(bool from_qr_pose);
/* Caller explicitly confirms physical arm zero and initializes drive first. */
bool Task1Sequence_Start(float travel_limit_mm, uint32_t now_ms);
void Task1Sequence_Update(uint32_t now_ms);
void Task1Sequence_Stop(void);
Task1SequenceState Task1Sequence_State(void);
AlignError Task1Sequence_Error(void);
bool Task1Sequence_GetTravel(float *forward_mm, float *left_mm);
#endif
