#ifndef TASK1_SEQUENCE_H
#define TASK1_SEQUENCE_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { TASK1_SEQUENCE_IDLE, TASK1_SEQUENCE_ROUTE, TASK1_SEQUENCE_WAIT_ARM,
  TASK1_SEQUENCE_ALIGNING, TASK1_SEQUENCE_DONE, TASK1_SEQUENCE_STOPPED,
  TASK1_SEQUENCE_FAULT, TASK1_SEQUENCE_PICK_PLACE, TASK1_SEQUENCE_SINGLE } Task1SequenceState;

void Task1Sequence_Init(void);
/* Caller explicitly confirms physical arm zero and initializes drive first. */
bool Task1Sequence_Start(uint32_t now_ms);
void Task1Sequence_Update(uint32_t now_ms);
void Task1Sequence_Stop(void);
Task1SequenceState Task1Sequence_State(void);
bool Task1Sequence_RouteOwnsChassis(void);
/* One-shot diagnostic notification, separate from the consumed arm trigger. */
bool Task1Sequence_TakeAlignmentResult(uint8_t *position);
#endif
