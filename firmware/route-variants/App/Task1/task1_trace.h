#ifndef TASK1_TRACE_H
#define TASK1_TRACE_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
#ifndef TASK1_TRACE_RETURN
#define TASK1_TRACE_RETURN 0
#endif
#define TASK1_TRACE_MAX_TRAVEL_UNITS (8LL*65536LL)
#define TASK1_TRACE_MAX_POINTS 96U
#define TASK1_TRACE_FRESH_MS 250U
#define TASK1_TRACE_TOL_UNITS 512LL /* ~1.96mm along the single vertical-line travel coordinate. */
typedef enum {TRACE_EMPTY,TRACE_RECORD,TRACE_FROZEN,TRACE_REPLAY,TRACE_AT_ANCHOR,TRACE_FAULT} Task1TraceState;
typedef enum {TRACE_OK,TRACE_IO,TRACE_FLAGS,TRACE_STALE,TRACE_JUMP,TRACE_FULL,TRACE_RANGE,TRACE_NO_ANCHOR,TRACE_NO_PROGRESS} Task1TraceError;
typedef struct {
 Task1TraceState state;Task1TraceError error;
 uint8_t points,index,stable_samples,fault_wheel; /* 0..3, or 0xff without a wheel. */
 uint32_t sequence,tick;
 int64_t current[4],anchor[4];
} Task1TraceStatus;
void Task1Trace_Init(void);
bool Task1Trace_Poll(uint32_t now);
/* Restart a stopped encoder sweep after parked arm work, preserving the anchor. */
bool Task1Trace_RefreshParked(void);
bool Task1Trace_Stable(void);
/* Net body-frame motion from the parked task entrance, in millimetres. */
bool Task1Trace_Displacement(float *forward_mm, float *left_mm);
/* Legacy name: capture parked observation START, not a centered pose. */
bool Task1Trace_SetVerifiedAnchor(void);
bool Task1Trace_Record(void);
bool Task1Trace_Freeze(void);
bool Task1Trace_BeginReplay(void);
bool Task1Trace_ReplayRpm(float rpm[4]);
void Task1Trace_Stop(void);
const Task1TraceStatus *Task1Trace_GetStatus(void);
#endif
